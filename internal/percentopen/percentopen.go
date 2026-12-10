// Package percentopen mirrors a leader gripper's opening onto a follower gripper through the
// gripper API's GetPercentOpen and SetPercentOpen. Both use the same scale, 0 = closed and
// 1 = open, so a value read off the leader is sent to the follower unchanged.
package percentopen

import (
	"context"
	"fmt"
	"math"
	"sync"
	"time"

	"go.viam.com/rdk/components/gripper"
	rdkgrpc "go.viam.com/rdk/grpc"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/resource"
)

// Gripper is the slice of gripper.Gripper used on either side: the leader is read with
// PercentOpen (and sent its hold commands with DoCommand), the follower is driven with
// SetPercentOpen and checked with Properties.
type Gripper interface {
	Name() resource.Name
	SetPercentOpen(ctx context.Context, percentOpen float64, extra map[string]interface{}) error
	PercentOpen(ctx context.Context, extra map[string]interface{}) (float64, error)
	Properties(ctx context.Context, extra map[string]interface{}) (gripper.Properties, error)
	DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error)
}

const (
	// Deadband is how much the opening must change before a new write, so sensor jitter on
	// the leader does not spam the follower.
	Deadband = 0.03
	// minInterval is the shortest time between two SetPercentOpen calls.
	minInterval = 50 * time.Millisecond
	// maxOutstanding is how many SetPercentOpen calls may be in flight at once.
	maxOutstanding = 2
	// writeTimeout bounds one SetPercentOpen call, which blocks until the jaws settle.
	writeTimeout = 10 * time.Second
)

// Read reads the leader's opening. A gripper that does not implement GetPercentOpen gets an
// error that says so, since viam-server has no fallback for the read.
func Read(ctx context.Context, g Gripper) (float64, error) {
	v, err := g.PercentOpen(ctx, nil)
	if err != nil {
		if rdkgrpc.IsUnimplementedError(err) {
			return 0, fmt.Errorf("leader gripper %q does not implement GetPercentOpen, which leader_gripper "+
				"mirroring needs; upgrade its module to one that does: %w", g.Name().ShortName(), err)
		}
		return 0, fmt.Errorf("read leader gripper: %w", err)
	}
	return v, nil
}

// Output streams openings to a follower gripper. Gripper modules that implement
// SetPercentOpen are latest-wins: a newer call retargets a move in progress and the older call
// returns a cancellation error. So Output does not wait for a call to return before sending the
// next: it sends the latest opening at most every minInterval with at most maxOutstanding calls
// in flight, and holds only the newest opening while it cannot send. A failure of a call that
// a newer call has superseded is expected and dropped; a failure of the newest call is kept
// for TakeErr.
type Output struct {
	g        Gripper
	interval time.Duration

	mu          sync.Mutex
	wg          sync.WaitGroup
	checked     bool
	outstanding int
	seq         uint64 // id of the newest call issued
	held        float64
	hasHeld     bool
	timer       *time.Timer
	lastSentAt  time.Time
	lastSent    float64
	sent        bool
	target      float64 // last opening accepted by Set
	accepted    bool
	err         error
	writes      uint64
}

// NewOutput returns an Output for g. g may be nil, in which case Set is a no-op.
func NewOutput(g Gripper) *Output {
	return &Output{g: g, interval: minInterval}
}

// Enabled reports whether Set does anything.
func (o *Output) Enabled() bool { return o.g != nil }

// Check asks the follower, once per Output, whether it supports SetPercentOpen. One that does
// not is still driven: viam-server opens it for an opening of 0.5 or more and closes it below
// that. Only an error other than Unimplemented is returned.
func (o *Output) Check(ctx context.Context, logger logging.Logger) error {
	if !o.Enabled() {
		return nil
	}
	o.mu.Lock()
	checked := o.checked
	o.mu.Unlock()
	if checked {
		return nil
	}
	name := o.g.Name().ShortName()
	props, err := o.g.Properties(ctx, nil)
	if err != nil && !rdkgrpc.IsUnimplementedError(err) {
		return fmt.Errorf("follower gripper %q properties: %w", name, err)
	}
	if err != nil || !props.PercentOpenSupported {
		logger.Infof("follower gripper %q does not support SetPercentOpen; viam-server will open it "+
			"for an opening of 0.5 or more and close it below that", name)
	}
	o.mu.Lock()
	o.checked = true
	o.mu.Unlock()
	return nil
}

// Set offers an opening, 0 (closed) to 1 (open). It returns whether the opening was accepted
// (it changed by at least Deadband); an accepted opening is sent now or as soon as it may be.
func (o *Output) Set(v float64) bool {
	if !o.Enabled() || math.IsNaN(v) {
		return false
	}
	v = math.Max(0, math.Min(1, v))
	o.mu.Lock()
	defer o.mu.Unlock()
	if o.accepted && math.Abs(v-o.target) < Deadband {
		return false
	}
	o.target, o.accepted = v, true
	o.held, o.hasHeld = v, true
	o.pumpLocked()
	return true
}

// pumpLocked sends the held opening if a call may start now, or arms a timer for when the
// interval has passed. A call returning pumps again. Caller holds o.mu.
func (o *Output) pumpLocked() {
	if !o.hasHeld || o.outstanding >= maxOutstanding || o.timer != nil {
		return
	}
	if wait := o.interval - time.Since(o.lastSentAt); o.sent && wait > 0 {
		o.wg.Add(1)
		var t *time.Timer
		t = time.AfterFunc(wait, func() {
			defer o.wg.Done()
			o.mu.Lock()
			defer o.mu.Unlock()
			if o.timer == t {
				o.timer = nil
				o.pumpLocked()
			}
		})
		o.timer = t
		return
	}
	v := o.held
	o.hasHeld = false
	if o.sent && v == o.lastSent {
		return
	}
	o.seq++
	o.outstanding++
	o.writes++
	o.lastSent, o.sent, o.lastSentAt = v, true, time.Now()
	o.wg.Add(1)
	go o.call(o.seq, v)
}

func (o *Output) call(id uint64, v float64) {
	defer o.wg.Done()
	ctx, cancel := context.WithTimeout(context.Background(), writeTimeout)
	err := o.g.SetPercentOpen(ctx, v, nil)
	cancel()
	o.mu.Lock()
	defer o.mu.Unlock()
	o.outstanding--
	// A call a newer one has superseded fails with a cancellation by design: not an error.
	if err != nil && id == o.seq {
		o.err = fmt.Errorf("set follower gripper to %.2f open: %w", v, err)
	}
	o.pumpLocked()
}

// Wait drops any held opening and blocks until no call is in flight. Calls are not cancelled:
// each ends when the gripper settles or its timeout passes.
func (o *Output) Wait() {
	o.mu.Lock()
	o.hasHeld = false
	if o.timer != nil && o.timer.Stop() {
		o.wg.Done()
	}
	o.timer = nil
	o.mu.Unlock()
	o.wg.Wait()
}

// Reset waits, then forgets the session so the next Set always sends.
func (o *Output) Reset() {
	o.Wait()
	o.mu.Lock()
	o.sent, o.accepted, o.err, o.writes = false, false, nil, 0
	o.target, o.lastSent, o.lastSentAt = 0, 0, time.Time{}
	o.mu.Unlock()
}

// Target is the last opening accepted by Set, 0..1.
func (o *Output) Target() float64 {
	o.mu.Lock()
	defer o.mu.Unlock()
	return o.target
}

// Writes is how many SetPercentOpen calls were issued this session.
func (o *Output) Writes() uint64 {
	o.mu.Lock()
	defer o.mu.Unlock()
	return o.writes
}

// TakeErr returns and clears the most recent failure of the newest call.
func (o *Output) TakeErr() error {
	o.mu.Lock()
	defer o.mu.Unlock()
	err := o.err
	o.err = nil
	return err
}

// RemovedKeys are the attributes of the DoCommand gripper adapter that SetPercentOpen and
// GetPercentOpen replaced. Both models embed them so a stale config fails with the reason,
// instead of running without the behaviour it asked for (rdk's attribute decoder ignores
// unknown keys).
type RemovedKeys struct {
	FollowerGripperMode      interface{} `json:"follower_gripper_mode,omitempty"`
	FollowerGripperCommand   interface{} `json:"follower_gripper_command,omitempty"`
	GripperRange             interface{} `json:"gripper_range,omitempty"`
	GripperInvert            interface{} `json:"gripper_invert,omitempty"`
	LeaderGripperReadCommand interface{} `json:"leader_gripper_read_command,omitempty"`
	LeaderGripperReadKey     interface{} `json:"leader_gripper_read_key,omitempty"`
}

// Validate rejects the first removed attribute that is set; model names the service model.
func (r RemovedKeys) Validate(model string) error {
	const instead = "the gripper API's SetPercentOpen (follower) and GetPercentOpen (leader) are used instead"
	for _, k := range []struct {
		key string
		v   interface{}
	}{
		{"follower_gripper_mode", r.FollowerGripperMode},
		{"follower_gripper_command", r.FollowerGripperCommand},
		{"gripper_range", r.GripperRange},
		{"gripper_invert", r.GripperInvert},
		{"leader_gripper_read_command", r.LeaderGripperReadCommand},
		{"leader_gripper_read_key", r.LeaderGripperReadKey},
	} {
		if k.v == nil {
			continue
		}
		if k.key == "gripper_invert" {
			return fmt.Errorf("%s was removed from %s; %s, and the gripper module owns the direction", k.key, model, instead)
		}
		return fmt.Errorf("%s was removed from %s; %s", k.key, model, instead)
	}
	return nil
}
