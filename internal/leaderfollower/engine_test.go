package leaderfollower

import (
	"context"
	"errors"
	"testing"
	"time"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/grpc"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/spatialmath"
	"go.viam.com/test"

	"teleop/internal/filter"
	"teleop/internal/pipeline"
	"teleop/internal/posemath"
	"teleop/internal/testfake"
)

// The engine tests run the loop fast and with the filter off, so every tick is a send
// candidate and assertions are about the mapping, not the smoothing.

var (
	jHome = []referenceframe.Input{0, 0, 0, 0, 0}
	jA    = []referenceframe.Input{0.3, -0.5, 0.8, 0.2, 0.1}
	jB    = []referenceframe.Input{-0.2, -0.3, 0.6, 0.4, -0.3}
)

type rig struct {
	leader   *testfake.Arm
	motion   *testfake.Motion
	leaderG  *testfake.Gripper
	followG  *testfake.Gripper
	logCount func(snippet string) int // log lines containing snippet
	engine   *Engine
	mapping  Mapping
	follower spatialmath.Pose
}

type rigOption func(*Config, *rig)

func withCapture() rigOption { return func(c *Config, _ *rig) { c.AlignOnStart = false } }
func withHold(h HoldConfig) rigOption {
	return func(c *Config, _ *rig) { c.Hold = h }
}
func withRotationOff() rigOption { return func(c *Config, _ *rig) { c.RotationEnabled = false } }
func withAlignLimit(mm float64) rigOption {
	return func(c *Config, _ *rig) { c.AlignMaxPositionErrorMM = mm }
}

// withRestarts turns on restarting after a pipeline error (the rig leaves it off).
func withRestarts(n int) rigOption {
	return func(c *Config, _ *rig) { c.PipelineErrorRestarts = n }
}

// withGrippers adds a leader gripper reporting opening and a follower gripper.
func withGrippers(opening float64) rigOption {
	return func(_ *Config, r *rig) {
		r.leaderG = testfake.NewGripper(opening)
		r.followG = testfake.NewGripper(0)
	}
}

// newRig builds an engine whose follower sits exactly where the leader at followerJoints
// would map, so an align is exact unless a test perturbs it. The leader starts at jHome.
func newRig(t *testing.T, followerJoints []referenceframe.Input, opts ...rigOption) *rig {
	t.Helper()
	model := testfake.Model(t)
	r := &rig{leader: testfake.NewArm(model, jHome)}
	r.mapping = Mapping{Scale: 2, Origin: spatialmath.NewPose(r3.Vector{X: 300}, ov(0, 0, 1, 90))}
	p, err := model.Transform(followerJoints)
	test.That(t, err, test.ShouldBeNil)
	r.follower = r.mapping.Forward(p)
	r.motion = testfake.NewMotion(r.follower)
	cfg := Config{
		Mapping:              r.mapping,
		RateHz:               200,
		RotationEnabled:      true,
		AlignOnStart:         true,
		Hold:                 HoldConfig{Mode: HoldManual},
		MoveTimeout:          time.Second,
		MaxConsecutiveErrors: 10,
		// Caps far out of the way: these tests are about the mapping. The caps have their own.
		MaxSpeedMMPerSec: 1e9,
		MaxRotDegPerSec:  1e9,
	}
	for _, o := range opts {
		o(&cfg, r)
	}
	logger, logs := logging.NewObservedTestLogger(t)
	r.logCount = func(snippet string) int { return logs.FilterMessageSnippet(snippet).Len() }
	deps := Deps{
		Leader:   r.leader,
		Pipeline: pipeline.New(r.motion, "builtin", "follower-gripper"),
		Logger:   logger,
	}
	if r.leaderG != nil {
		deps.LeaderGripper = r.leaderG
		deps.FollowerGripper = r.followG
	}
	r.engine, err = New(deps, cfg)
	test.That(t, err, test.ShouldBeNil)
	t.Cleanup(func() { _ = r.engine.Stop(context.Background()) })
	return r
}

func waitFor(t *testing.T, what string, cond func() bool) {
	t.Helper()
	deadline := time.Now().Add(3 * time.Second)
	for time.Now().Before(deadline) {
		if cond() {
			return
		}
		time.Sleep(2 * time.Millisecond)
	}
	t.Fatalf("timed out waiting for %s", what)
}

func (r *rig) waitForMoves(t *testing.T, n int) {
	t.Helper()
	waitFor(t, "moves", func() bool { return r.motion.MoveCount() >= n })
}

func TestStartWithAlignMovesTheLeaderToTheFollowerAndNotTheOtherWayRound(t *testing.T) {
	r := newRig(t, jA)
	ctx := context.Background()
	test.That(t, r.engine.Start(ctx), test.ShouldBeNil)

	// The leader was driven (one blocking move, no vendor extras) to where it maps onto the
	// follower; the follower was registered at its own pose and asked to go nowhere else.
	test.That(t, r.leader.Moves, test.ShouldHaveLength, 1)
	test.That(t, r.leader.Moves[0], test.ShouldBeNil)
	al := r.engine.Align()
	test.That(t, al.Aligned, test.ShouldBeTrue)
	test.That(t, al.PositionErrorMM, test.ShouldBeLessThan, 1)
	test.That(t, r.motion.StartCount(), test.ShouldEqual, 1)
	regAt := referenceframe.ProtobufToPoseInFrame(r.motion.Starts[0].Destination).Pose()
	poseAlmostEqual(t, regAt, r.follower, 1e-6, 1e-6)

	r.waitForMoves(t, 1)
	poseAlmostEqual(t, r.motion.LastMove(), r.follower, 1, 1)
	st := r.engine.Status()
	test.That(t, st.Running, test.ShouldBeTrue)
	test.That(t, st.SessionID, test.ShouldNotBeEmpty)
	test.That(t, st.LeaderHeld, test.ShouldBeTrue)
}

func TestFirstMirroredTargetEqualsTheFollowersPoseEvenWhenTheLeaderCannotReachIt(t *testing.T) {
	r := newRig(t, jA)
	// Twist the follower about an axis the 5-DoF leader cannot follow: the align is now
	// best effort and the gap must be absorbed, not sent.
	r.follower = spatialmath.Compose(r.follower, spatialmath.NewPoseFromOrientation(ov(1, 0, 0, 25)))
	r.motion.SetPose(r.follower)
	test.That(t, r.engine.Start(context.Background()), test.ShouldBeNil)
	al := r.engine.Align()
	test.That(t, al.OrientationErrorDeg, test.ShouldBeGreaterThan, 1)
	test.That(t, al.Residual.IsZero(), test.ShouldBeFalse)
	r.waitForMoves(t, 1)
	poseAlmostEqual(t, r.motion.LastMove(), r.follower, 1e-3, 1e-3)
}

func TestCaptureStartMovesNothingAndMirrorsDeltas(t *testing.T) {
	// The follower is somewhere unrelated to where the leader is.
	r := newRig(t, jB, withCapture())
	far := spatialmath.NewPose(r3.Vector{X: 900, Y: 400, Z: 300}, ov(0, 0, -1, 0))
	r.motion.SetPose(far)
	test.That(t, r.engine.Start(context.Background()), test.ShouldBeNil)
	test.That(t, r.leader.Moves, test.ShouldBeEmpty) // nothing drove the leader
	al := r.engine.Align()
	test.That(t, al.Aligned, test.ShouldBeFalse)
	test.That(t, al.PositionErrorMM, test.ShouldBeGreaterThan, 50) // the gap is real...
	r.waitForMoves(t, 1)
	poseAlmostEqual(t, r.motion.LastMove(), far, 1e-3, 1e-3) // ...and absorbed

	// Now the hand moves the leader: the follower target moves by scale × the leader's
	// tip delta, from where the follower was.
	before, _ := r.leader.Model().Transform(jHome)
	after, _ := r.leader.Model().Transform(jA)
	r.leader.SetJoints(jA)
	wantDelta := r.mapping.Forward(after).Point().Sub(r.mapping.Forward(before).Point())
	waitFor(t, "the mirrored delta", func() bool {
		m := r.motion.LastMove()
		return m != nil && m.Point().Sub(far.Point()).Sub(wantDelta).Norm() < 1e-3
	})
}

func TestAlignRefusesWhenTheFollowerIsTooFarAwayAndTouchesNothing(t *testing.T) {
	r := newRig(t, jA, withAlignLimit(5))
	r.motion.SetPose(spatialmath.NewPose(r3.Vector{X: 5000}, spatialmath.NewZeroOrientation()))
	err := r.engine.Start(context.Background())
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, err.Error(), test.ShouldContainSubstring, "cannot get within 5 mm")
	test.That(t, r.leader.Moves, test.ShouldBeEmpty)
	test.That(t, r.leader.ManualCalls, test.ShouldBeEmpty)
	test.That(t, r.motion.StartCount(), test.ShouldEqual, 0)
	test.That(t, r.engine.Status().Running, test.ShouldBeFalse)
}

func TestAlignAcceptsAJointStoppingShortAndCompensates(t *testing.T) {
	r := newRig(t, jA)
	// The wrist pitch clamps well short of what the IK will ask for (it solves to about
	// 38 deg for this pose), as an arm clamping to its calibrated range does. The move
	// "succeeds", the gap is absorbed, the follower does not move on start.
	r.leader.ClampMax = []referenceframe.Input{10, 10, 10, 0.2, 10}
	test.That(t, r.engine.Start(context.Background()), test.ShouldBeNil)
	al := r.engine.Align()
	test.That(t, al.PositionErrorMM, test.ShouldBeGreaterThan, 5)
	r.waitForMoves(t, 1)
	poseAlmostEqual(t, r.motion.LastMove(), r.follower, 1e-3, 1e-3)

	// With a limit configured the same short stop is refused and the leader released.
	r2 := newRig(t, jA, withAlignLimit(2))
	r2.leader.ClampMax = []referenceframe.Input{10, 10, 10, 0.2, 10}
	err := r2.engine.Start(context.Background())
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, err.Error(), test.ShouldContainSubstring, "stopped short")
	test.That(t, r2.leader.InManualMode(), test.ShouldBeFalse)
	test.That(t, r2.motion.StartCount(), test.ShouldEqual, 0)
}

func TestAlignRefusesALeaderThatAcceptsTheMoveButDoesNotMove(t *testing.T) {
	r := newRig(t, jA, withAlignLimit(5))
	r.leader.Limp = true
	err := r.engine.Start(context.Background())
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, err.Error(), test.ShouldContainSubstring, "no joint moved")
	test.That(t, r.motion.StartCount(), test.ShouldEqual, 0)

	// Best-effort mode only warns and absorbs the whole gap.
	r2 := newRig(t, jA)
	r2.leader.Limp = true
	test.That(t, r2.engine.Start(context.Background()), test.ShouldBeNil)
	r2.waitForMoves(t, 1)
	poseAlmostEqual(t, r2.motion.LastMove(), r2.follower, 1e-3, 1e-3)
}

func TestHoldManualUsesTheArmAPIAndRefusesAnArmWithoutIt(t *testing.T) {
	r := newRig(t, jA)
	ctx := context.Background()
	test.That(t, r.engine.Start(ctx), test.ShouldBeNil)
	// Exit before the align move (a crashed session may have left it compliant), enter after.
	test.That(t, r.leader.ManualCalls, test.ShouldResemble, []bool{false, true})
	test.That(t, r.leader.InManualMode(), test.ShouldBeTrue)
	test.That(t, r.leader.CommandNames(), test.ShouldBeEmpty) // nothing vendor-specific
	test.That(t, r.engine.Stop(ctx), test.ShouldBeNil)
	test.That(t, r.leader.ManualCalls, test.ShouldResemble, []bool{false, true, false})
	test.That(t, r.motion.StopCount(), test.ShouldEqual, 1)
	st := r.engine.Status()
	test.That(t, st.Running, test.ShouldBeFalse)
	test.That(t, st.LeaderHeld, test.ShouldBeFalse)
	test.That(t, st.StoppedReason, test.ShouldEqual, StopReasonStopped)

	r2 := newRig(t, jA)
	r2.leader.SupportsManual = false
	err := r2.engine.Start(ctx)
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, err.Error(), test.ShouldContainSubstring, "does not support manual mode")
	test.That(t, r2.motion.StartCount(), test.ShouldEqual, 0)

	r3 := newRig(t, jA)
	r3.leader.ManualErr = errors.New("servo 4 refused its gain read")
	err = r3.engine.Start(ctx)
	test.That(t, err.Error(), test.ShouldContainSubstring, "enter leader manual mode")
	test.That(t, r3.engine.Status().Running, test.ShouldBeFalse)
}

func TestHoldNoneSendsTheLeaderNothing(t *testing.T) {
	r := newRig(t, jA, withHold(HoldConfig{Mode: HoldNone}))
	test.That(t, r.engine.Start(context.Background()), test.ShouldBeNil)
	test.That(t, r.engine.Stop(context.Background()), test.ShouldBeNil)
	test.That(t, r.leader.ManualCalls, test.ShouldBeEmpty)
	test.That(t, r.leader.CommandNames(), test.ShouldBeEmpty)
	test.That(t, r.engine.Status().LeaderHeld, test.ShouldBeFalse)
}

func TestHoldCustomSendsTheConfiguredListsInOrderAndAbortsOnAnAfterStartFailure(t *testing.T) {
	hold := HoldConfig{Mode: HoldCustom, Leader: LeaderCommands{
		BeforeStart: []map[string]interface{}{{"command": "exit_hold"}},
		AfterStart:  []map[string]interface{}{{"command": "enter_hold", "gain": 2.0}, {"command": "second"}},
		OnStop:      []map[string]interface{}{{"command": "release"}},
	}, Gripper: GripperCommands{
		OnStart: []map[string]interface{}{{"command": "free_trigger"}},
		OnStop:  []map[string]interface{}{{"command": "lock_trigger"}},
	}}
	r := newRig(t, jA, withHold(hold), withGrippers(0.5))
	ctx := context.Background()
	test.That(t, r.engine.Start(ctx), test.ShouldBeNil)
	test.That(t, r.leader.CommandNames(), test.ShouldResemble, []string{"exit_hold", "enter_hold", "second"})
	test.That(t, r.leader.Commands[1]["gain"], test.ShouldEqual, 2.0)
	test.That(t, r.leader.ManualCalls, test.ShouldBeEmpty)
	test.That(t, r.leaderG.LastWrite()["command"], test.ShouldEqual, "free_trigger")
	test.That(t, r.engine.Status().LeaderHeld, test.ShouldBeTrue)
	test.That(t, r.engine.Stop(ctx), test.ShouldBeNil)
	test.That(t, r.leader.CommandNames(), test.ShouldResemble, []string{"exit_hold", "enter_hold", "second", "release"})
	test.That(t, r.leaderG.LastWrite()["command"], test.ShouldEqual, "lock_trigger")

	// A failing after_start aborts Start, sends on_stop, and registers nothing.
	r2 := newRig(t, jA, withHold(hold), withGrippers(0.5))
	r2.leader.FailCommand, r2.leader.FailCommandErr = "second", errors.New("overload")
	err := r2.engine.Start(ctx)
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, err.Error(), test.ShouldContainSubstring, "leader_commands.after_start[1]")
	test.That(t, r2.leader.CommandNames(), test.ShouldResemble, []string{"exit_hold", "enter_hold", "second", "release"})
	test.That(t, r2.motion.StartCount(), test.ShouldEqual, 0)
	test.That(t, r2.engine.Status().LeaderHeld, test.ShouldBeFalse)
}

func TestOnlyOneMoveIsInFlightAndTheRestAreDropped(t *testing.T) {
	r := newRig(t, jA)
	// A slow cap keeps the follower catching up, so every tick has a new target to offer.
	r.engine.limiter = filter.NewLimiter(1, 1e9)
	r.motion.MoveWait = make(chan struct{})
	released := false
	t.Cleanup(func() {
		if !released {
			close(r.motion.MoveWait) // never leave the cleanup Stop waiting on a blocked move
		}
	})
	test.That(t, r.engine.Start(context.Background()), test.ShouldBeNil)
	r.leader.SetJoints(jB)
	waitFor(t, "drops", func() bool { return r.engine.Status().Dropped >= 5 })
	st := r.engine.Status()
	test.That(t, st.Sends, test.ShouldEqual, 1)
	test.That(t, st.Running, test.ShouldBeTrue)
	close(r.motion.MoveWait)
	released = true
	waitFor(t, "more sends", func() bool { return r.engine.Status().Sends >= 2 })
}

func TestALostSessionStopsTheLoopButLeavesTheLeaderHeld(t *testing.T) {
	r := newRig(t, jA)
	ctx := context.Background()
	test.That(t, r.engine.Start(ctx), test.ShouldBeNil)
	r.motion.SetMoveError(errors.New(`component "follower-gripper" not registered in teleop pipeline; registered: []`))
	r.leader.SetJoints(jB)
	waitFor(t, "loop to stop", func() bool { return !r.engine.Status().Running })
	st := r.engine.Status()
	test.That(t, st.StoppedReason, test.ShouldEqual, StopReasonSessionLost)
	test.That(t, st.LeaderHeld, test.ShouldBeTrue) // a hand may be on it
	test.That(t, st.LastError, test.ShouldContainSubstring, "session lost")
	test.That(t, st.ErrorsTotal, test.ShouldBeGreaterThanOrEqualTo, 1)
	test.That(t, st.LastErrorAt, test.ShouldNotBeEmpty)
	test.That(t, r.leader.InManualMode(), test.ShouldBeTrue)
	// Stop releases it; a later Start on the dead session releases first, then re-aligns.
	test.That(t, r.engine.Stop(ctx), test.ShouldBeNil)
	test.That(t, r.leader.InManualMode(), test.ShouldBeFalse)
	test.That(t, r.engine.Status().LeaderHeld, test.ShouldBeFalse)
}

func TestRepeatedReadFailuresStopTheLoopAsMaxErrors(t *testing.T) {
	r := newRig(t, jA)
	test.That(t, r.engine.Start(context.Background()), test.ShouldBeNil)
	r.leader.SetFailRead(errors.New("checksum"))
	waitFor(t, "loop to stop", func() bool { return !r.engine.Status().Running })
	st := r.engine.Status()
	test.That(t, st.StoppedReason, test.ShouldEqual, StopReasonMaxErrors)
	test.That(t, st.ConsecutiveErrors, test.ShouldEqual, 10)
	test.That(t, st.LastError, test.ShouldContainSubstring, "checksum")
	test.That(t, st.LeaderHeld, test.ShouldBeTrue)
}

func TestRotationDisabledHoldsTheFollowersStartOrientation(t *testing.T) {
	r := newRig(t, jA, withRotationOff())
	test.That(t, r.engine.Start(context.Background()), test.ShouldBeNil)
	rolled := append([]referenceframe.Input(nil), jA...)
	rolled[4] += 1.2 // wrist roll: a pure orientation change at the leader
	r.leader.SetJoints(rolled)
	time.Sleep(50 * time.Millisecond) // many ticks at 200 Hz
	last := r.motion.LastMove()
	test.That(t, posemath.AngleBetweenDeg(last, r.follower), test.ShouldBeLessThan, 1e-6)

	// With rotation on, the same roll reaches the follower.
	r2 := newRig(t, jA)
	test.That(t, r2.engine.Start(context.Background()), test.ShouldBeNil)
	r2.leader.SetJoints(rolled)
	waitFor(t, "the roll", func() bool {
		m := r2.motion.LastMove()
		return m != nil && posemath.AngleBetweenDeg(m, r2.follower) > 30
	})
}

func TestGripperMirrorsTheLeadersOpeningStraightThroughOnChange(t *testing.T) {
	r := newRig(t, jA, withGrippers(0.25))
	test.That(t, r.engine.Start(context.Background()), test.ShouldBeNil)
	waitFor(t, "first gripper write", func() bool { return r.followG.SetCount() >= 1 })
	test.That(t, r.followG.LastSet(), test.ShouldEqual, 0.25) // same scale, no inversion
	time.Sleep(30 * time.Millisecond)                         // many ticks at the same opening
	test.That(t, r.followG.SetCount(), test.ShouldEqual, 1)
	r.leaderG.SetOpening(0.26) // inside the deadband
	time.Sleep(80 * time.Millisecond)
	test.That(t, r.followG.SetCount(), test.ShouldEqual, 1)
	r.leaderG.SetOpening(0.6)
	waitFor(t, "second gripper write", func() bool { return r.followG.SetCount() >= 2 })
	test.That(t, r.followG.LastSet(), test.ShouldEqual, 0.6)
	st := r.engine.Status()
	test.That(t, st.GripperPct, test.ShouldEqual, 60)
	test.That(t, st.GripperWrites, test.ShouldEqual, 2)
	test.That(t, st.GripperReadMs, test.ShouldBeGreaterThanOrEqualTo, 0)
	test.That(t, r.followG.WriteCount(), test.ShouldEqual, 0) // no DoCommand
}

func TestABlockingFollowerGripperDoesNotStallTheMirrorLoop(t *testing.T) {
	r := newRig(t, jA, withGrippers(0.5))
	r.followG.Block = make(chan struct{})
	test.That(t, r.engine.Start(context.Background()), test.ShouldBeNil)
	waitFor(t, "gripper write", func() bool { return r.followG.SetCount() >= 1 })
	c0 := r.engine.Status().Cycles
	waitFor(t, "cycles while the jaw is moving", func() bool { return r.engine.Status().Cycles > c0+20 })
	r.leaderG.SetOpening(0.7)
	waitFor(t, "a second write while the first is outstanding", func() bool { return r.followG.SetCount() >= 2 })
	r.leaderG.SetOpening(0.8)
	r.leaderG.SetOpening(0.9)
	time.Sleep(80 * time.Millisecond)
	test.That(t, r.followG.SetCount(), test.ShouldEqual, 2) // two outstanding: the rest is held
	close(r.followG.Block)
	waitFor(t, "held write", func() bool { return r.followG.SetCount() >= 3 })
	time.Sleep(80 * time.Millisecond)
	test.That(t, r.followG.SetCalls(), test.ShouldResemble, []float64{0.5, 0.7, 0.9}) // the latest, not every step
}

func TestALeaderGripperWithoutGetPercentOpenFailsStartByName(t *testing.T) {
	r := newRig(t, jA, withGrippers(0.5))
	r.leaderG.ReadErr = grpc.UnimplementedError
	err := r.engine.Start(context.Background())
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, err.Error(), test.ShouldContainSubstring, `leader gripper "gripper" does not implement GetPercentOpen`)
	test.That(t, r.motion.StartCount(), test.ShouldEqual, 0)
	test.That(t, r.leader.InManualMode(), test.ShouldBeFalse) // released
}

func TestAFollowerWithoutSetPercentOpenIsLoggedAndStillDriven(t *testing.T) {
	r := newRig(t, jA, withGrippers(0.5))
	r.followG.Unsupported = true
	ctx := context.Background()
	test.That(t, r.engine.Start(ctx), test.ShouldBeNil)
	waitFor(t, "gripper write", func() bool { return r.followG.SetCount() >= 1 })
	test.That(t, r.engine.Stop(ctx), test.ShouldBeNil)
	test.That(t, r.engine.Start(ctx), test.ShouldBeNil)
	test.That(t, r.logCount("does not support SetPercentOpen"), test.ShouldEqual, 1)

	// Any other Properties failure fails Start and releases the leader.
	r2 := newRig(t, jA, withGrippers(0.5))
	r2.followG.PropsErr = errors.New("connection refused")
	err := r2.engine.Start(ctx)
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, err.Error(), test.ShouldContainSubstring, "connection refused")
	test.That(t, r2.motion.StartCount(), test.ShouldEqual, 0)
	test.That(t, r2.leader.InManualMode(), test.ShouldBeFalse)
}

func TestAFailingFollowerGripperWriteDoesNotStopTheLoop(t *testing.T) {
	r := newRig(t, jA, withGrippers(0.5))
	r.followG.FailSet = errors.New("jaw stuck")
	test.That(t, r.engine.Start(context.Background()), test.ShouldBeNil)
	waitFor(t, "gripper write", func() bool { return r.followG.SetCount() >= 1 })
	c0 := r.engine.Status().Cycles
	waitFor(t, "cycles", func() bool { return r.engine.Status().Cycles > c0+20 })
	test.That(t, r.engine.Status().Running, test.ShouldBeTrue)
	test.That(t, r.engine.Status().ConsecutiveErrors, test.ShouldEqual, 0)
	test.That(t, r.logCount("set follower gripper to 0.50 open: jaw stuck"), test.ShouldBeGreaterThanOrEqualTo, 1)
}

// TestAPipelineErrorStopsTheLoopAndUnregistersTheFollower: the sends keep succeeding when
// the pipeline fails (teleop_move only stores a pose), so the status poll must stop the loop,
// and the follower must leave the pipeline at once so an arm whose driver clears its own
// faults cannot resume toward the last target.
func TestAPipelineErrorStopsTheLoopAndUnregistersTheFollower(t *testing.T) {
	r := newRig(t, jA, withRestarts(0)) // restarting disabled: stop and stay stopped
	ctx := context.Background()
	test.That(t, r.engine.Start(ctx), test.ShouldBeNil)
	r.motion.SetStatusError("xArm: Emergency Stop Button Pushed In")
	waitFor(t, "loop stop", func() bool { return !r.engine.Status().Running })
	st := r.engine.Status()
	test.That(t, st.StoppedReason, test.ShouldEqual, StopReasonPipelineError)
	test.That(t, st.PipelineError, test.ShouldEqual, "xArm: Emergency Stop Button Pushed In")
	test.That(t, st.LastError, test.ShouldContainSubstring, "Emergency Stop")
	test.That(t, r.motion.StopCount(), test.ShouldEqual, 1) // unregistered without waiting for Stop
	test.That(t, st.LeaderHeld, test.ShouldBeTrue)          // the hand may be on it

	// While the pipeline still reports it, start is refused and the leader is let go.
	test.That(t, r.engine.Stop(ctx), test.ShouldBeNil)
	err := r.engine.Start(ctx)
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, err.Error(), test.ShouldContainSubstring, "Emergency Stop")
	test.That(t, r.motion.StartCount(), test.ShouldEqual, 1)
	test.That(t, r.leader.InManualMode(), test.ShouldBeFalse)

	test.That(t, r.engine.Status().Restarts, test.ShouldEqual, 0)
	test.That(t, r.engine.Status().RestartPending, test.ShouldBeFalse)

	r.motion.SetStatusError("")
	test.That(t, r.engine.Start(ctx), test.ShouldBeNil)
	time.Sleep(50 * time.Millisecond)
	test.That(t, r.engine.Status().Running, test.ShouldBeTrue)
}

// TestAPipelineErrorRestartsTheSessionFromTheFollowersCurrentPose: once the pipeline clears
// its error, the engine runs Start again: the follower is re-registered where it is now and
// the leader re-aligned to it, so nothing jumps to the pre-fault target.
func TestAPipelineErrorRestartsTheSessionFromTheFollowersCurrentPose(t *testing.T) {
	r := newRig(t, jA, withRestarts(3))
	r.engine.restartDelay = 100 * time.Millisecond
	test.That(t, r.engine.Start(context.Background()), test.ShouldBeNil)
	r.motion.SetStatusError("teleop arm stream is closed")
	waitFor(t, "loop stop", func() bool { return r.motion.StopCount() == 1 })
	st := r.engine.Status()
	test.That(t, st.StoppedReason, test.ShouldEqual, StopReasonPipelineError)
	test.That(t, st.RestartPending, test.ShouldBeTrue)

	// The arm is healthy and moved a little; the pipeline drops its error.
	moved := spatialmath.Compose(spatialmath.NewPoseFromPoint(r3.Vector{X: 20}), r.follower)
	r.motion.SetPose(moved)
	r.motion.SetStatusError("")
	waitFor(t, "restart", func() bool { return r.engine.Status().Restarts == 1 })
	st = r.engine.Status()
	test.That(t, st.Running, test.ShouldBeTrue)
	test.That(t, st.RestartPending, test.ShouldBeFalse)
	test.That(t, st.StoppedReason, test.ShouldEqual, StopReasonNone)
	test.That(t, r.motion.StartCount(), test.ShouldEqual, 2)
	regAt := referenceframe.ProtobufToPoseInFrame(r.motion.Starts[1].Destination).Pose()
	poseAlmostEqual(t, regAt, moved, 1e-6, 1e-6)
	test.That(t, r.leader.Moves, test.ShouldHaveLength, 2) // re-aligned to the moved follower
	poseAlmostEqual(t, r.engine.Align().FollowerPose, moved, 1e-6, 1e-6)
	test.That(t, st.LeaderHeld, test.ShouldBeTrue)
	n := r.motion.MoveCount()
	waitFor(t, "mirroring again", func() bool { return r.motion.MoveCount() > n })
}

func TestAPersistentPipelineErrorExhaustsTheRestartsAndStaysStopped(t *testing.T) {
	r := newRig(t, jA, withRestarts(2))
	r.engine.restartDelay = time.Millisecond
	test.That(t, r.engine.Start(context.Background()), test.ShouldBeNil)
	r.motion.SetStatusError("xArm: Emergency Stop Button Pushed In")
	waitFor(t, "restarts to give up", func() bool {
		st := r.engine.Status()
		return !st.Running && !st.RestartPending
	})
	st := r.engine.Status()
	test.That(t, st.StoppedReason, test.ShouldEqual, StopReasonPipelineError)
	test.That(t, st.Restarts, test.ShouldEqual, 0)
	test.That(t, r.motion.StartCount(), test.ShouldEqual, 1)  // each attempt refused before registering
	test.That(t, r.leader.InManualMode(), test.ShouldBeFalse) // the failed Start let the leader go
	test.That(t, r.logCount("restart attempt 1/2 failed"), test.ShouldEqual, 1)
	test.That(t, r.logCount("restart attempt 2/2 failed"), test.ShouldEqual, 1)
	test.That(t, r.logCount("staying stopped"), test.ShouldEqual, 1)
}

func TestStopDuringTheRestartBackoffCancelsTheRestart(t *testing.T) {
	r := newRig(t, jA, withRestarts(3))
	r.engine.restartDelay = time.Hour
	ctx := context.Background()
	test.That(t, r.engine.Start(ctx), test.ShouldBeNil)
	r.motion.SetStatusError("teleop arm stream is closed")
	waitFor(t, "restart pending", func() bool { return r.engine.Status().RestartPending })
	r.motion.SetStatusError("")

	stopped := make(chan error, 1)
	go func() { stopped <- r.engine.Stop(ctx) }()
	select {
	case err := <-stopped:
		test.That(t, err, test.ShouldBeNil)
	case <-time.After(3 * time.Second):
		t.Fatal("Stop did not cancel the pending restart")
	}
	st := r.engine.Status()
	test.That(t, st.RestartPending, test.ShouldBeFalse)
	test.That(t, st.StoppedReason, test.ShouldEqual, StopReasonStopped)
	test.That(t, st.LeaderHeld, test.ShouldBeFalse)
	test.That(t, r.motion.StartCount(), test.ShouldEqual, 1)
	test.That(t, r.logCount("restart attempt"), test.ShouldEqual, 0)
}

func TestAFastLeaderIsFollowedAtTheCappedSpeed(t *testing.T) {
	r := newRig(t, jA, withCapture())
	r.engine.cfg.MaxSpeedMMPerSec, r.engine.cfg.MaxRotDegPerSec = 250, 180
	r.engine.limiter = filter.NewLimiter(250, 180)
	test.That(t, r.engine.Start(context.Background()), test.ShouldBeNil)
	r.waitForMoves(t, 1)
	r.leader.SetJoints(jB)                         // one tick: a jump of hundreds of mm at scale 2
	before, _ := r.leader.Model().Transform(jHome) // the rig's leader starts at home
	after, _ := r.leader.Model().Transform(jB)
	wantPt := r.follower.Point().Add(r.mapping.Forward(after).Point().Sub(r.mapping.Forward(before).Point()))
	waitFor(t, "arrival", func() bool {
		m := r.motion.LastMove()
		return m != nil && m.Point().Sub(wantPt).Norm() < 1e-3
	})
	moves := r.motion.MovePoses()
	for i := 1; i < len(moves); i++ {
		test.That(t, moves[i].Point().Sub(moves[i-1].Point()).Norm(), test.ShouldBeLessThanOrEqualTo, 250*0.1+1e-6)
	}
	test.That(t, len(moves), test.ShouldBeGreaterThan, 5)
	test.That(t, r.engine.Status().SpeedLimited, test.ShouldBeGreaterThan, 0)
}

func TestStartIsIdempotentAndStopWithoutStartIsANoOp(t *testing.T) {
	r := newRig(t, jA)
	ctx := context.Background()
	test.That(t, r.engine.Stop(ctx), test.ShouldBeNil)
	test.That(t, r.motion.StopCount(), test.ShouldEqual, 0)
	test.That(t, r.engine.Start(ctx), test.ShouldBeNil)
	test.That(t, r.engine.Start(ctx), test.ShouldBeNil)
	test.That(t, r.motion.StartCount(), test.ShouldEqual, 1)
	test.That(t, r.engine.Align().PosesMap()["aligned"], test.ShouldBeTrue)
}
