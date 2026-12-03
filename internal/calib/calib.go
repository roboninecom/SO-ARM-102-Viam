// Package calib converts between raw Feetech STS encoder counts and joint angles.
package calib

import (
	"fmt"
	"math"
)

const (
	// CountsPerRev is the encoder resolution of the STS3215, STS3235 and STS3250 servos.
	CountsPerRev = 4096
	// MaxCount is the largest goal position a servo accepts in position mode.
	MaxCount = CountsPerRev - 1
	// Center is the raw count a calibrated joint reads at its zero angle.
	Center = CountsPerRev / 2
	// maxOffset is the largest magnitude the position offset register holds (sign bit 11).
	maxOffset = 1<<11 - 1
)

// Joint maps one servo's raw counts onto a kinematic joint angle in radians.
type Joint struct {
	Name string
	// Zero is the raw count the servo reports when the joint is at 0 rad in the kinematics.
	Zero int
	// Direction is +1 when raw counts grow with the joint angle, -1 otherwise.
	Direction int
	// Lower and Upper are the joint limits in radians.
	Lower, Upper float64
}

// Validate checks the calibration and that the whole joint range fits on the encoder
// without crossing the 4095/0 wrap, where position mode would drive the long way round.
func (j Joint) Validate() error {
	if j.Direction != 1 && j.Direction != -1 {
		return fmt.Errorf("joint %s: direction must be 1 or -1, got %d", j.Name, j.Direction)
	}
	if j.Zero < 0 || j.Zero > MaxCount {
		return fmt.Errorf("joint %s: zero position %d outside 0..%d", j.Name, j.Zero, MaxCount)
	}
	for _, limit := range []float64{j.Lower, j.Upper} {
		c := j.Zero + j.Direction*RadiansToCounts(limit)
		if c < 0 || c > MaxCount {
			return fmt.Errorf(
				"joint %s: limit %.1f° maps to raw count %d, outside 0..%d; calibrate the arm (DoCommand set_zero) "+
					"or set zero_positions so the joint range does not cross the encoder wrap",
				j.Name, limit*180/math.Pi, c, MaxCount)
		}
	}
	return nil
}

// ToRadians converts a raw servo count into the joint angle.
func (j Joint) ToRadians(raw int) float64 {
	d := raw - j.Zero
	// Fold into [-2048, 2048) so a reading just across the encoder wrap stays continuous.
	d = ((d+Center)%CountsPerRev+CountsPerRev)%CountsPerRev - Center
	return float64(j.Direction*d) * 2 * math.Pi / CountsPerRev
}

// ToCounts converts a joint angle into a raw goal count, rejecting angles outside the joint limits.
func (j Joint) ToCounts(rad float64) (int, error) {
	const eps = 1e-6
	if rad < j.Lower-eps || rad > j.Upper+eps {
		return 0, fmt.Errorf("joint %s: %.2f° outside limits %.2f°..%.2f°",
			j.Name, rad*180/math.Pi, j.Lower*180/math.Pi, j.Upper*180/math.Pi)
	}
	c := j.Zero + j.Direction*RadiansToCounts(rad)
	if c < 0 || c > MaxCount {
		return 0, fmt.Errorf("joint %s: %.2f° maps to raw count %d outside 0..%d", j.Name, rad*180/math.Pi, c, MaxCount)
	}
	return c, nil
}

// RadiansToCounts converts an angle to encoder counts.
func RadiansToCounts(rad float64) int {
	return int(math.Round(rad * CountsPerRev / (2 * math.Pi)))
}

// CountsToRadians converts encoder counts to an angle.
func CountsToRadians(counts int) float64 {
	return float64(counts) * 2 * math.Pi / CountsPerRev
}

// HomingOffset returns the position offset register value that makes a servo whose
// uncorrected reading is raw report Center instead. The servo reports raw - offset.
func HomingOffset(raw int) (int, error) {
	off := raw - Center
	if off < -maxOffset || off > maxOffset {
		return 0, fmt.Errorf("offset %d outside ±%d; turn the servo horn slightly and retry", off, maxOffset)
	}
	return off, nil
}

// EncodeSignMagnitude encodes v with the sign in bit signBit, as the STS position offset register expects.
func EncodeSignMagnitude(v, signBit int) uint16 {
	if v < 0 {
		return uint16(-v) | 1<<signBit
	}
	return uint16(v)
}
