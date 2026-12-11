package leaderfollower

import (
	"context"
	"time"
)

// scheduleRestartLocked starts the restart goroutine after tick stopped the loop on a
// pipeline error, unless restarting is disabled or the budget is spent. Caller holds e.mu.
func (e *Engine) scheduleRestartLocked(fault string) {
	limit := e.cfg.PipelineErrorRestarts
	if limit <= 0 {
		return
	}
	if e.restartAttempts >= limit {
		e.deps.Logger.Errorf("leader-follower: all %d restart attempts after pipeline errors are spent; staying stopped", limit)
		return
	}
	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan struct{})
	e.restartPending, e.restartCancel, e.restartDone = true, cancel, done
	go e.restartAfterFault(ctx, cancel, done, fault)
}

// cancelRestartLocked cancels the pending restart, if any, and returns the channel closed
// when its goroutine has exited (nil if there is none). Caller holds e.mu.
func (e *Engine) cancelRestartLocked() <-chan struct{} {
	if e.restartCancel == nil {
		return nil
	}
	e.restartCancel()
	e.restartPending = false
	return e.restartDone
}

// restartAfterFault runs Start's sequence again after a backoff, up to the remaining budget.
// Start re-aligns or re-captures the leader against the follower's current pose and refuses
// while the pipeline still reports the error, so an attempt fails until the fault is gone.
func (e *Engine) restartAfterFault(ctx context.Context, cancel context.CancelFunc, done chan struct{}, fault string) {
	defer close(done)
	defer cancel()
	defer func() {
		e.mu.Lock()
		if e.restartDone == done {
			e.restartPending, e.restartCancel = false, nil
		}
		e.mu.Unlock()
	}()
	limit := e.cfg.PipelineErrorRestarts
	for {
		e.mu.Lock()
		if ctx.Err() != nil { // cancelled under e.mu, so the budget is not touched after Start resets it
			e.mu.Unlock()
			return
		}
		if e.restartAttempts >= limit {
			e.mu.Unlock()
			e.deps.Logger.Errorf("leader-follower: %d restart attempts after the pipeline error failed; staying stopped", limit)
			return
		}
		e.restartAttempts++
		n := e.restartAttempts
		e.mu.Unlock()

		timer := time.NewTimer(e.restartDelay << min(n-1, 5))
		select {
		case <-ctx.Done():
			timer.Stop()
			return
		case <-timer.C:
		}

		e.opMu.Lock()
		e.mu.Lock()
		if ctx.Err() != nil || e.running {
			e.mu.Unlock()
			e.opMu.Unlock()
			return
		}
		e.deps.Logger.Warnf("leader-follower restart attempt %d/%d after pipeline error: %s", n, limit, fault)
		// Not ctx: a cancel mid-attempt must not cut short the leader release of a failed Start.
		// Stop waits for the attempt on opMu and then stops what it started.
		err := e.startLocked(context.Background())
		if err == nil {
			e.restarts++
			e.restartedAt = e.deps.Now()
			if e.restartDone == done {
				e.restartPending, e.restartCancel = false, nil
			}
		}
		e.mu.Unlock()
		e.opMu.Unlock()
		if err == nil {
			e.deps.Logger.Infof("leader-follower restarted after pipeline error (attempt %d/%d)", n, limit)
			return
		}
		e.deps.Logger.Warnf("leader-follower restart attempt %d/%d failed: %v", n, limit, err)
	}
}
