/**
 * Copyright (c) 2019, Bosch Engineering Center Cluj and BFMC organizers
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:

 * 1. Redistributions of source code must retain the above copyright notice, this
 *    list of conditions and the following disclaimer.

 * 2. Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.

 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.

 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE
*/

/* Include guard */
#ifndef CUBICSPLINE_HPP
#define CUBICSPLINE_HPP

#include <stdint.h>

namespace utils
{
    /**
     * @brief Evaluates a piecewise cubic spline in fixed-point integer arithmetic.
     *
     * Segment i covers [knots[i], knots[i+1]] and is
     * (a*dx^3 + b*dx^2 + c*dx + d) / scale, with dx = x - knots[i] and
     * {a, b, c, d} = coeffs[i]. An x outside [knots[0], knots[nSeg]] is clamped
     * to the nearest end knot, so the result never extrapolates.
     * The result is rounded to the nearest integer.
     *
     * The Brain's tests (tests/test_calibration.py) mirror this function in
     * Python: keep the two in step.
     *
     * @param x       input value (speed in mm/s, or steering angle in deci-degrees)
     * @param knots   nSeg + 1 ascending knots
     * @param coeffs  nSeg rows of {a, b, c, d}, each multiplied by scale
     * @param nSeg    number of segments, at least 1
     * @param scale   fixed-point scale of the coefficients
     * @return the evaluated value (PWM pulse width in µs)
     */
    inline int64_t evalCubicSpline(int64_t x, const int64_t* knots, const int64_t (*coeffs)[4], int nSeg, int64_t scale)
    {
        // Clamp to the fitted range
        if (x < knots[0]) x = knots[0];
        if (x > knots[nSeg]) x = knots[nSeg];

        // Find the segment that contains x
        int segment = nSeg - 1;
        for (int i = 0; i < nSeg; i++)
        {
            if (x <= knots[i + 1])
            {
                segment = i;
                break;
            }
        }

        // Horner evaluation of a*dx^3 + b*dx^2 + c*dx + d
        const int64_t dx = x - knots[segment];
        const int64_t* c = coeffs[segment];
        const int64_t y = ((c[0] * dx + c[1]) * dx + c[2]) * dx + c[3];

        // Round half away from zero (integer division truncates toward zero)
        return (y >= 0 ? y + scale / 2 : y - scale / 2) / scale;
    }
}; // namespace utils

#endif // CUBICSPLINE_HPP
