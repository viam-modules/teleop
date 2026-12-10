package percentopen

import (
	"context"
	"errors"
	"runtime"
	"testing"
	"time"

	"go.viam.com/rdk/grpc"
	"go.viam.com/rdk/logging"
	"go.viam.com/test"

	"teleop/internal/testfake"
)

func waitFor(t *testing.T, what string, cond func() bool) {
	t.Helper()
	deadline := time.Now().Add(3 * time.Second)
	for time.Now().Before(deadline) {
		if cond() {
			return
		}
		time.Sleep(time.Millisecond)
	}
	t.Fatalf("timed out waiting for %s", what)
}

// fastOutput returns an Output whose interval does not slow the test down.
func fastOutput(g Gripper) *Output {
	o := NewOutput(g)
	o.interval = time.Millisecond
	return o
}

func TestValuesPassStraightThrough(t *testing.T) {
	g := testfake.NewGripper(0)
	o := fastOutput(g)
	test.That(t, o.Set(0.25), test.ShouldBeTrue)
	o.Wait()
	test.That(t, g.SetCalls(), test.ShouldResemble, []float64{0.25})
	test.That(t, o.Target(), test.ShouldEqual, 0.25)
	test.That(t, o.Writes(), test.ShouldEqual, 1)

	// Out of range is clamped, since viam-server rejects it.
	test.That(t, o.Set(1.5), test.ShouldBeTrue)
	waitFor(t, "the clamped value", func() bool { return g.SetCount() == 2 })
	o.Wait()
	test.That(t, g.LastSet(), test.ShouldEqual, 1.0)
}

func TestANilGripperIsDisabled(t *testing.T) {
	o := NewOutput(nil)
	test.That(t, o.Enabled(), test.ShouldBeFalse)
	test.That(t, o.Set(0.5), test.ShouldBeFalse)
	test.That(t, o.Check(context.Background(), logging.NewTestLogger(t)), test.ShouldBeNil)
	o.Wait()
}

func TestStreamsWithoutWaitingAtMostTwoOutstandingAndHoldsOnlyTheNewest(t *testing.T) {
	g := testfake.NewGripper(0)
	g.Block = make(chan struct{})
	o := fastOutput(g)

	o.Set(0.1)
	waitFor(t, "first call", func() bool { return g.SetCount() == 1 })
	o.Set(0.2) // sent although the first has not returned
	waitFor(t, "second call", func() bool { return g.SetCount() == 2 })
	o.Set(0.3) // two outstanding: held
	o.Set(0.4) // replaces the held 0.3
	time.Sleep(20 * time.Millisecond)
	test.That(t, g.SetCount(), test.ShouldEqual, 2)

	close(g.Block)
	waitFor(t, "the held value", func() bool { return g.SetCount() == 3 })
	o.Wait()
	test.That(t, g.SetCalls(), test.ShouldResemble, []float64{0.1, 0.2, 0.4})
	test.That(t, g.MaxActive(), test.ShouldEqual, 2)
	test.That(t, o.Writes(), test.ShouldEqual, 3)
	test.That(t, o.TakeErr(), test.ShouldBeNil)
}

func TestMinimumIntervalBetweenCalls(t *testing.T) {
	g := testfake.NewGripper(0)
	o := NewOutput(g) // the real 50 ms
	start := time.Now()
	o.Set(0.1)
	o.Set(0.5)
	o.Set(0.9) // replaces 0.5 while the interval runs
	waitFor(t, "first call", func() bool { return g.SetCount() >= 1 })
	test.That(t, g.SetCount(), test.ShouldEqual, 1)
	waitFor(t, "second call", func() bool { return g.SetCount() == 2 })
	test.That(t, time.Since(start), test.ShouldBeGreaterThanOrEqualTo, minInterval)
	o.Wait()
	test.That(t, g.SetCalls(), test.ShouldResemble, []float64{0.1, 0.9})
}

func TestDeadbandAndNoRepeatOfTheLastValueSent(t *testing.T) {
	g := testfake.NewGripper(0)
	o := fastOutput(g)
	test.That(t, o.Set(0.5), test.ShouldBeTrue)
	o.Wait()
	test.That(t, o.Set(0.52), test.ShouldBeFalse) // within the deadband
	test.That(t, o.Set(0.48), test.ShouldBeFalse)
	o.Wait()
	test.That(t, g.SetCount(), test.ShouldEqual, 1)
	test.That(t, o.Set(0.54), test.ShouldBeTrue)
	waitFor(t, "the second value", func() bool { return g.SetCount() == 2 })
	o.Wait()
	test.That(t, g.SetCalls(), test.ShouldResemble, []float64{0.5, 0.54})

	// A held value equal to the last one sent is not sent again.
	g2 := testfake.NewGripper(0)
	g2.Block = make(chan struct{})
	o2 := fastOutput(g2)
	o2.Set(0.5)
	waitFor(t, "first", func() bool { return g2.SetCount() == 1 })
	o2.Set(0.6)
	waitFor(t, "second", func() bool { return g2.SetCount() == 2 })
	o2.Set(0.7) // held
	o2.Set(0.6) // replaces it, and equals the last sent
	close(g2.Block)
	time.Sleep(20 * time.Millisecond)
	o2.Wait()
	test.That(t, g2.SetCalls(), test.ShouldResemble, []float64{0.5, 0.6})
}

func TestASupersededFailureIsNotAnError(t *testing.T) {
	g := testfake.NewGripper(0)
	g.Block = make(chan struct{})
	g.LatestWins = true
	o := fastOutput(g)
	o.Set(0.1)
	waitFor(t, "first call", func() bool { return g.SetCount() == 1 })
	o.Set(0.8) // cancels the first, which returns an error
	waitFor(t, "second call", func() bool { return g.SetCount() == 2 })
	time.Sleep(10 * time.Millisecond)
	test.That(t, o.TakeErr(), test.ShouldBeNil)
	close(g.Block)
	o.Wait()
	test.That(t, o.TakeErr(), test.ShouldBeNil)
	test.That(t, g.SetCalls(), test.ShouldResemble, []float64{0.1, 0.8})
}

func TestAFailureOfTheNewestCallIsSurfacedOnce(t *testing.T) {
	g := testfake.NewGripper(0)
	g.FailSet = errors.New("jaw fault")
	o := fastOutput(g)
	o.Set(0.3)
	o.Wait()
	err := o.TakeErr()
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, err.Error(), test.ShouldContainSubstring, "set follower gripper to 0.30 open: jaw fault")
	test.That(t, o.TakeErr(), test.ShouldBeNil)
}

func TestWaitDropsTheHeldValueAndWaitsForOutstandingCalls(t *testing.T) {
	g := testfake.NewGripper(0)
	g.Block = make(chan struct{})
	o := fastOutput(g)
	o.Set(0.1)
	waitFor(t, "first", func() bool { return g.SetCount() == 1 })
	o.Set(0.2)
	waitFor(t, "second", func() bool { return g.SetCount() == 2 })
	o.Set(0.3) // held

	done := make(chan struct{})
	go func() { o.Wait(); close(done) }()
	select {
	case <-done:
		t.Fatal("Wait returned with calls outstanding")
	case <-time.After(20 * time.Millisecond):
	}
	close(g.Block)
	<-done
	test.That(t, g.SetCalls(), test.ShouldResemble, []float64{0.1, 0.2})

	// A value held for the interval is dropped too.
	g2 := testfake.NewGripper(0)
	o2 := NewOutput(g2)
	o2.interval = time.Hour
	o2.Set(0.1)
	waitFor(t, "first", func() bool { return g2.SetCount() == 1 })
	o2.Set(0.5)
	o2.Wait() // does not wait an hour
	test.That(t, g2.SetCalls(), test.ShouldResemble, []float64{0.1})
}

func TestResetStartsANewSession(t *testing.T) {
	g := testfake.NewGripper(0)
	g.FailSet = errors.New("boom")
	o := fastOutput(g)
	o.Set(0.5)
	o.Wait()
	o.Reset()
	test.That(t, o.TakeErr(), test.ShouldBeNil)
	test.That(t, o.Writes(), test.ShouldEqual, 0)
	test.That(t, o.Target(), test.ShouldEqual, 0)

	g.FailSet = nil
	test.That(t, o.Set(0.5), test.ShouldBeTrue) // the same value is sent again after a reset
	o.Wait()
	test.That(t, g.SetCalls(), test.ShouldResemble, []float64{0.5, 0.5})
}

func TestNoGoroutineOutlivesWait(t *testing.T) {
	before := runtime.NumGoroutine()
	g := testfake.NewGripper(0)
	g.Block = make(chan struct{})
	g.LatestWins = true
	o := fastOutput(g)
	for i := 0; i < 50; i++ {
		o.Set(float64(i%10) / 10)
		time.Sleep(time.Millisecond)
	}
	close(g.Block)
	o.Wait()
	waitFor(t, "goroutines to exit", func() bool { return runtime.NumGoroutine() <= before })
}

func TestCheckLogsAnUnsupportedFollowerOnceAndCarriesOn(t *testing.T) {
	ctx := context.Background()
	for _, tc := range []struct {
		name string
		set  func(*testfake.Gripper)
	}{
		{"unsupported", func(g *testfake.Gripper) { g.Unsupported = true }},
		{"unimplemented", func(g *testfake.Gripper) { g.PropsErr = grpc.UnimplementedError }},
	} {
		t.Run(tc.name, func(t *testing.T) {
			logger, logs := logging.NewObservedTestLogger(t)
			g := testfake.NewGripper(0)
			tc.set(g)
			o := fastOutput(g)
			test.That(t, o.Check(ctx, logger), test.ShouldBeNil)
			test.That(t, o.Check(ctx, logger), test.ShouldBeNil)
			test.That(t, logs.FilterMessageSnippet(`follower gripper "gripper" does not support SetPercentOpen`).Len(), test.ShouldEqual, 1)
		})
	}

	logger, logs := logging.NewObservedTestLogger(t)
	g := testfake.NewGripper(0)
	test.That(t, NewOutput(g).Check(ctx, logger), test.ShouldBeNil)
	test.That(t, logs.Len(), test.ShouldEqual, 0)

	g.PropsErr = errors.New("connection refused")
	err := NewOutput(g).Check(ctx, logger)
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, err.Error(), test.ShouldContainSubstring, `follower gripper "gripper" properties: connection refused`)
}

func TestReadNamesALeaderWithoutGetPercentOpen(t *testing.T) {
	ctx := context.Background()
	g := testfake.NewGripper(0.25)
	v, err := Read(ctx, g)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, v, test.ShouldEqual, 0.25)

	g.ReadErr = grpc.UnimplementedError
	_, err = Read(ctx, g)
	test.That(t, err.Error(), test.ShouldContainSubstring, `leader gripper "gripper" does not implement GetPercentOpen`)
	test.That(t, err.Error(), test.ShouldContainSubstring, "upgrade its module")

	g.ReadErr = errors.New("bus timeout")
	_, err = Read(ctx, g)
	test.That(t, err.Error(), test.ShouldContainSubstring, "read leader gripper: bus timeout")
}

func TestRemovedKeysAreRejectedByName(t *testing.T) {
	test.That(t, RemovedKeys{}.Validate("m"), test.ShouldBeNil)
	err := RemovedKeys{GripperRange: 850.0}.Validate("viam:teleop:clutch")
	test.That(t, err.Error(), test.ShouldEqual, "gripper_range was removed from viam:teleop:clutch; "+
		"the gripper API's SetPercentOpen (follower) and GetPercentOpen (leader) are used instead")
	err = RemovedKeys{GripperInvert: false}.Validate("m")
	test.That(t, err.Error(), test.ShouldContainSubstring, "and the gripper module owns the direction")
}
