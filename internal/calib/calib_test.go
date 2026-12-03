package calib

import (
	"math"
	"testing"
)

func TestRoundTrip(t *testing.T) {
	for _, dir := range []int{1, -1} {
		j := Joint{Name: "j", Zero: Center, Direction: dir, Lower: -3, Upper: 3}
		if err := j.Validate(); err != nil {
			t.Fatal(err)
		}
		for _, rad := range []float64{-3, -1.2, 0, 0.5, 3} {
			c, err := j.ToCounts(rad)
			if err != nil {
				t.Fatal(err)
			}
			if got := j.ToRadians(c); math.Abs(got-rad) > 2*math.Pi/CountsPerRev {
				t.Errorf("dir %d: %v -> %d -> %v", dir, rad, c, got)
			}
		}
	}
}

func TestToCountsRejectsOutOfLimits(t *testing.T) {
	j := Joint{Name: "j", Zero: Center, Direction: 1, Lower: -1, Upper: 1}
	if _, err := j.ToCounts(1.1); err == nil {
		t.Fatal("expected an error above the upper limit")
	}
}

func TestValidateRejectsWrap(t *testing.T) {
	// Zero near the encoder end: a +90° limit would land past 4095.
	j := Joint{Name: "j", Zero: 4000, Direction: 1, Lower: -0.5, Upper: math.Pi / 2}
	if err := j.Validate(); err == nil {
		t.Fatal("expected a wrap error")
	}
}

func TestToRadiansAcrossWrap(t *testing.T) {
	j := Joint{Name: "j", Zero: 4090, Direction: 1, Lower: -1, Upper: 1}
	// 10 counts past zero, read after the wrap.
	if got, want := j.ToRadians(4), CountsToRadians(10); math.Abs(got-want) > 1e-9 {
		t.Fatalf("got %v want %v", got, want)
	}
}

func TestHomingOffset(t *testing.T) {
	off, err := HomingOffset(3000)
	if err != nil || off != 952 {
		t.Fatalf("got %d, %v", off, err)
	}
	if got := EncodeSignMagnitude(-5, 11); got != 5|1<<11 {
		t.Fatalf("got %#x", got)
	}
}
