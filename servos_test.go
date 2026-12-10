package soarm102

import (
	"errors"
	"testing"

	"github.com/hipsterbrown/feetech-servo/feetech"
	"go.viam.com/rdk/logging"
)

func TestConditionFlagsTolerated(t *testing.T) {
	c := &feetechChain{ids: []int{1, 2}, logger: logging.NewTestLogger(t), flags: map[int]feetech.StatusError{}}
	flagged := &feetech.SyncReadError{Op: "sync_read", Status: map[int]feetech.StatusError{2: feetech.ErrOverload}}
	if err := c.tolerate(flagged); err != nil {
		t.Fatalf("overload flag treated as a failed read: %v", err)
	}
	if c.flags[2] != feetech.ErrOverload || len(c.flags) != 1 {
		t.Errorf("flags %v, want servo 2 overloaded", c.flags)
	}
	// A clean read clears the flags.
	if err := c.tolerate(nil); err != nil || len(c.flags) != 0 {
		t.Errorf("flags %v after a clean read", c.flags)
	}
	// A rejected request or a missing reply is still an error.
	for _, err := range []error{
		&feetech.ServoError{ID: 1, Op: "sync_read", Status: feetech.ErrChecksum},
		&feetech.ServoError{ID: 1, Op: "sync_read", Err: feetech.ErrNoResponse},
		errors.New("port closed"),
	} {
		if c.tolerate(err) == nil {
			t.Errorf("%v tolerated", err)
		}
	}
}
