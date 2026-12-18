using System.Numerics;

using Rat = GeoCore.BigRational;

namespace GeoCore
{
    /// <summary>Opt-in counters for BigRationalClass births. Set CAMBER_RATIONAL_STATS=1.</summary>
    public static class RationalAllocStats
    {
        public static readonly bool Enabled =
            string.Equals(Environment.GetEnvironmentVariable("CAMBER_RATIONAL_STATS"), "1", StringComparison.Ordinal);

        public static long ClassCtor;
        public static long HybridBoxFromRat;
        public static long OpAddRational;
        public static long OpSubRational;
        public static long OpMulRational;
        public static long OpDivRational;
        public static long SimplifyBox;
        public static long LimitGrowthBox;

        public static void Reset()
        {
            ClassCtor = HybridBoxFromRat = OpAddRational = OpSubRational = OpMulRational = OpDivRational =
                SimplifyBox = LimitGrowthBox = 0;
        }

        public static string Format() =>
            $"classCtor={ClassCtor} hybridBox={HybridBoxFromRat} " +
            $"op+={OpAddRational} op-={OpSubRational} op*={OpMulRational} op/={OpDivRational} " +
            $"simplifyBox={SimplifyBox} limitGrowthBox={LimitGrowthBox}";
    }

    // Used to have a nullable BigRational - consumes less memory if not used
    public class BigRationalClass
    {
        //public BigRational Value;
        public Rat Value;

        public BigRationalClass(Rat value)
        {
            if (RationalAllocStats.Enabled)
                Interlocked.Increment(ref RationalAllocStats.ClassCtor);
            Value = value;
        }

        public void Simplify()
        {
            Value.Simplify();
        }

        // Cached exact floor/ceiling. They depend only on the numeric value, which Simplify never
        // changes, so racing threads at worst compute the same answer twice.
        private long cachedFloor;
        private int boundsState; // 0 = not computed, 1 = floor/ceiling fit Int64, 2 = they do not

        public bool TryGetIntegerBounds(out long floor, out long ceiling)
        {
            int state = Volatile.Read(ref boundsState);
            if (state == 0)
            {
                state = ComputeIntegerBounds(out long computed) ? 1 : 2;
                cachedFloor = computed;
                Volatile.Write(ref boundsState, state);
            }
            floor = cachedFloor;
            ceiling = floor;
            if (state != 1) return false;
            // An exact integer has floor == ceiling; encode the fractional case by checking again cheaply.
            ceiling = floor + (cachedHasFraction ? 1 : 0);
            return true;
        }

        private bool cachedHasFraction;

        // Cached double approximation, relative error below 1e-15. Like the bounds above it
        // depends only on the numeric value, so racing threads publish the same answer.
        private double cachedApprox;
        private int approxState; // 0 = not computed, 1 = valid, 2 = unavailable

        public bool TryGetApproximateDouble(out double approximation)
        {
            int state = Volatile.Read(ref approxState);
            if (state == 0)
            {
                state = ComputeApproximateDouble(out double computed) ? 1 : 2;
                cachedApprox = computed;
                Volatile.Write(ref approxState, state);
            }
            approximation = cachedApprox;
            return state == 1;
        }

        private bool ComputeApproximateDouble(out double approximation)
        {
            approximation = 0;
            var numerator = Value.FastNumerator;
            var denominator = Value.FastDenominator;
            if (denominator.Sign <= 0)
                return false;
            numerator.ToScaledDouble(out double n, out int numeratorExponent);
            denominator.ToScaledDouble(out double d, out int denominatorExponent);
            // Each conversion, the division and the final power-of-two scaling round at most
            // once, and truncating the lower limbs adds under 2^-64: within 6 * 2^-53 overall.
            double quotient = n / d;
            long exponent = (long)numeratorExponent - denominatorExponent;
            if (exponent > 2000 || exponent < -2000)
                return false;
            approximation = Math.ScaleB(quotient, (int)exponent);
            return double.IsFinite(approximation);
        }

        private bool ComputeIntegerBounds(out long floor)
        {
            floor = 0;
            var numerator = Value.FastNumerator;
            var denominator = Value.FastDenominator;
            if (denominator.Sign <= 0) return false;
            var quotient = numerator / denominator;
            if (!quotient.TryGetInt64(out long q) || q == long.MinValue || q == long.MaxValue) return false;
            bool fraction = !(numerator - quotient * denominator).IsZero;
            floor = fraction && numerator.Sign < 0 ? q - 1 : q;
            cachedHasFraction = fraction;
            return true;
        }

        public void LimitGrowth()
        {
            Value.LimitGrowth();
        }
        public int Sign()
        {
            return Value.Sign;
        }
        public BigInteger Numerator()
        {
            return Value.Numerator;
        }
        public BigInteger Denominator()
        {
            return Value.Denominator;
        }

        public int NormalizedHashCode()
        {
            return Value.GetNormalizedHashCode();
        }
    }

    public struct BigRationalHybrid : IEquatable<BigRationalHybrid>
    {
        private BigRationalClass rationalValue; // Shared by ordinary struct copies; detach before mutation
        private long value;
        private bool isSimplified;
        private bool isLongValue; // true if long value is active, false if rationalValue is active

        public static readonly BigRationalHybrid Zero = new BigRationalHybrid(0);
        public static readonly BigRationalHybrid One = new BigRationalHybrid(1);

        public BigRationalHybrid(int value)
        {
            this.value = value;
            rationalValue = null;
            isSimplified = true;
            isLongValue = true;
        }
        public BigRationalHybrid(long value)
        {
            this.value = value;
            rationalValue = null;
            isSimplified = true;
            isLongValue = true;
        }
        /// <summary>
        /// A double within a relative error of 1e-15 of the exact value, cached per value.
        /// False when the magnitude is too large for the filter; callers must then stay exact.
        /// </summary>
        public bool TryApproximate(out double approximation)
        {
            if (isLongValue)
            {
                approximation = value;
                return true;
            }
            return rationalValue.TryGetApproximateDouble(out approximation);
        }

        /// <summary>The exact value of a finite double without System.Numerics temporaries.</summary>
        public static BigRationalHybrid FromDouble(double value) => new BigRationalHybrid(new Rat(value));

        public BigRationalHybrid(BigInteger num, BigInteger denom)
            : this(new Rat(num, denom))
        {            
        }

        public BigInteger Numerator()
        {
            if (isLongValue)
                return value;
            return rationalValue.Numerator();
        }
        public BigInteger Denominator()
        {
            if (isLongValue)
                return 1;
            return rationalValue.Denominator();
        }


        // Value copies can share the read-only wrapper. Simplify detaches before
        // mutation, so eager deep copies would allocate twice when a copied key
        // is normalized. Neither hashing nor arithmetic writes the wrapper.
        // Keep field-wise copying: whole-struct assignment caused a measured
        // .NET 10 deduplication regression (see benchmarks/RationalHashing).
        public BigRationalHybrid(BigRationalHybrid source)
        {
            value = source.value;
            rationalValue = source.rationalValue;
            isSimplified = source.isSimplified;
            isLongValue = source.isLongValue;
        }

        /// <summary>Build from an exact <see cref="BigRational"/> (may allocate a wrapper).</summary>
        public BigRationalHybrid(BigRational value)
        {
            this.value = 0; // Not used when isLongValue is false
            rationalValue = null;
            isSimplified = false;
            isLongValue = false;
            // An already coprime fraction must not pay for another GCD. Integers
            // that fit in a long use the same fast path Simplify would reach.
            if (TryPromoteToLong(ref value, out long integer))
            {
                this.value = integer;
                isSimplified = true;
                isLongValue = true;
                return;
            }
            // Cancel shared 2/3/5 only when that yields a long integer. Otherwise
            // keep the caller's unreduced representation (Numerator/Denominator
            // observability and hash-before-Simplify behavior).
            var trimmed = value;
            trimmed.LimitGrowth();
            if (TryPromoteToLong(ref trimmed, out integer))
            {
                this.value = integer;
                isSimplified = true;
                isLongValue = true;
                return;
            }
            if (RationalAllocStats.Enabled)
                Interlocked.Increment(ref RationalAllocStats.HybridBoxFromRat);
            rationalValue = new BigRationalClass(value);
            isSimplified = value.IsReduced;
        }

        /// <summary>Exact value as <see cref="BigRational"/> (no wrapper allocation for the long path).</summary>
        public BigRational ToBigRational() => GetRationalValue();

        /// <summary>
        /// True when <paramref name="value"/> is an integer that fits in <see cref="long"/>.
        /// Denominator must be 1 (unit); the fraction need not be marked reduced yet.
        /// </summary>
        private static bool TryPromoteToLong(ref Rat value, out long integer)
        {
            integer = 0;
            return value.FastDenominator.IsUnit && value.FastNumerator.TryGetInt64(out integer);
        }

        // This is the only method that mutates a BigRationalHybrid in place.
        public void Simplify()
        {
            if (isSimplified)
                return;
            if (isLongValue)
            {
                isSimplified = true;
                return;
            }

            // Work on a private Rat copy so shared wrappers are never mutated.
            Rat work = rationalValue == null ? (Rat)value : rationalValue.Value;
            work.Simplify();
            if (TryPromoteToLong(ref work, out long integer))
            {
                value = integer;
                isLongValue = true;
                rationalValue = null;
                isSimplified = true;
                return;
            }

            // Non-long result still needs a detached wrapper for concurrent readers.
            if (RationalAllocStats.Enabled)
                Interlocked.Increment(ref RationalAllocStats.SimplifyBox);
            rationalValue = new BigRationalClass(work);
            isSimplified = true;
        }

        /// <summary>
        /// Drops shared factors of 2, 3, and 5 so later products stay smaller.
        /// Leaves the value unmarked unless that reduction is already complete,
        /// so a later hash still computes the real GCD.
        /// </summary>
        public void LimitGrowth()
        {
            if (isSimplified || isLongValue)
                return;

            Rat work = rationalValue == null ? (Rat)value : rationalValue.Value;
            work.LimitGrowth();
            if (TryPromoteToLong(ref work, out long integer))
            {
                value = integer;
                isLongValue = true;
                isSimplified = true;
                rationalValue = null;
                return;
            }

            // Detach before publishing the trimmed fraction.
            if (RationalAllocStats.Enabled)
                Interlocked.Increment(ref RationalAllocStats.LimitGrowthBox);
            rationalValue = new BigRationalClass(work);
            isSimplified = work.IsReduced;
        }

        public bool IsInt32
        {
            get { return isLongValue && value >= int.MinValue && value <= int.MaxValue; }
        }

        /// <summary>True when this value uses the allocation-free Int64 representation.</summary>
        public bool IsLong => isLongValue;

        public double ToDouble()
        {
            if (isLongValue)
                return value;

            return (double)rationalValue.Value;
        }
        //TODO: return long
        public int ToIntRoundDown()
        {
            if (isLongValue)
                return (int)value;
            int v = (int)rationalValue.Value;
            while (v > rationalValue.Value)
                --v;
            return v;
        }
        public long ToLongRoundDown()
        {
            if (isLongValue)
                return value;
            long v = (long)rationalValue.Value;
            while (v > rationalValue.Value)
                --v;
            return v;
        }
        public long ToLongRoundUp()
        {
            if (isLongValue)
                return value;
            long v = (long)rationalValue.Value;
            while (v < rationalValue.Value)
                ++v;
            return v;
        }

        public int Sign()
        {
            if (!isLongValue)
            {
                var s = rationalValue.Sign();
                return s;
                //if (rationalValue.Value > 0)
                //    return 1;
                //else if (rationalValue.Value < 0)
                //    return -1;
                //return 0;
            }
            return Math.Sign(value);
        }

        public static BigRationalHybrid Abs(BigRationalHybrid x)
        {
            if (x < Zero)
                return -x;
            return x;
        }

        public static BigRationalHybrid Max(in BigRationalHybrid a, in BigRationalHybrid b)
        {
            // If a is greater than or equal to b, return a; otherwise return b.
            return (a >= b) ? a : b;
        }

        public static BigRationalHybrid Min(in BigRationalHybrid a, in BigRationalHybrid b)
        {
            // If a is less than or equal to b, return a; otherwise return b.
            return (a <= b) ? a : b;
        }

        public int CompareTo(in BigRationalHybrid b)
        {
            if (isLongValue && b.isLongValue) return value.CompareTo(b.value);
            return GetRationalValue().CompareTo(b.GetRationalValue());
        }

        public static int Sign(in BigRationalHybrid a)
        {
            if (a < Zero) return -1;
            if (a > Zero) return 1;
            return 0;
        }

        /// <summary>
        /// Exact sign of (uxÂ·vy âˆ’ uyÂ·vx). Fuses the two products and subtraction into one BigInteger
        /// comparison when rationals are involved, and uses 128-bit integer arithmetic when all four
        /// values are in the long fast path (same result as <c>ux * vy - uy * vx</c> then <see cref="Sign"/>).
        /// </summary>
        public static int SignOfCrossProduct(in BigRationalHybrid ux, in BigRationalHybrid vy,
            in BigRationalHybrid uy, in BigRationalHybrid vx)
        {
            if (ux.isLongValue && vy.isLongValue && uy.isLongValue && vx.isLongValue)
            {
                Int128 p = (Int128)ux.value * vy.value;
                Int128 q = (Int128)uy.value * vx.value;
                // Opposite signs decide the result without subtracting. The
                // subtraction could otherwise overflow signed Int128.
                if (p >= 0 && q < 0) return 1;
                if (p < 0 && q >= 0) return -1;
                Int128 d = p - q;
                if (d > 0) return 1;
                if (d < 0) return -1;
                return 0;
            }

            GetFastNumDenom(in ux, out FastBigInteger nUx, out FastBigInteger dUx);
            GetFastNumDenom(in vy, out FastBigInteger nVy, out FastBigInteger dVy);
            GetFastNumDenom(in uy, out FastBigInteger nUy, out FastBigInteger dUy);
            GetFastNumDenom(in vx, out FastBigInteger nVx, out FastBigInteger dVx);
            FastBigInteger t1 = (nUx * nVy) * (dUy * dVx);
            FastBigInteger t2 = (nUy * nVx) * (dUx * dVy);
            return t1.CompareTo(t2);
        }

        /// <summary>
        /// Exact in-circle sign when all eight coordinates use the long fast path.
        /// Same predicate as Delaunay <c>InCircle</c>; uses <see cref="Int128"/> like integer coordinates.
        /// Returns false when rational arithmetic is required.
        /// </summary>
        public static bool TryInCircleSign(
            in BigRationalHybrid pax, in BigRationalHybrid pay,
            in BigRationalHybrid pbx, in BigRationalHybrid pby,
            in BigRationalHybrid pcx, in BigRationalHybrid pcy,
            in BigRationalHybrid pdx, in BigRationalHybrid pdy,
            out int sign)
        {
            sign = 0;
            if (!pax.isLongValue || !pay.isLongValue || !pbx.isLongValue || !pby.isLongValue ||
                !pcx.isLongValue || !pcy.isLongValue || !pdx.isLongValue || !pdy.isLongValue)
                return false;

            // Widen before subtracting, including opposite Int32 endpoints.
            Int128 adx = (Int128)pax.value - pdx.value;
            Int128 ady = (Int128)pay.value - pdy.value;
            Int128 bdx = (Int128)pbx.value - pdx.value;
            Int128 bdy = (Int128)pby.value - pdy.value;
            Int128 cdx = (Int128)pcx.value - pdx.value;
            Int128 cdy = (Int128)pcy.value - pdy.value;
            // Six fourth-degree products are bounded by 12 * limit^4.
            // Larger inputs must use the caller's arbitrary-precision path.
            const long limit = 1L << 30;
            if (Int128.Abs(adx) > limit || Int128.Abs(ady) > limit ||
                Int128.Abs(bdx) > limit || Int128.Abs(bdy) > limit ||
                Int128.Abs(cdx) > limit || Int128.Abs(cdy) > limit)
                return false;

            Int128 abdet = adx * bdy - bdx * ady;
            Int128 bcdet = bdx * cdy - cdx * bdy;
            Int128 cadet = cdx * ady - adx * cdy;
            Int128 alift = adx * adx + ady * ady;
            Int128 blift = bdx * bdx + bdy * bdy;
            Int128 clift = cdx * cdx + cdy * cdy;

            Int128 result = alift * bcdet + blift * cadet + clift * abdet;

            if (result > 0) sign = 1;
            else if (result < 0) sign = -1;
            return true;
        }

        public static long Orient3DFastCount;
        public static long Orient3DSlowCount;
        public static long Orient3DFilterHitCount;
        public static long Orient3DFilterMissCount;

        /// <summary>
        /// Exact orientation sign. Uses Int128 for Int32 coordinates, certified
        /// integer bounds for suitable rationals, and BigInteger otherwise.
        /// See ExactOrientation.md for error and overflow bounds.
        /// </summary>
        public static int SignOfOrient3D(
            in BigRationalHybrid pax, in BigRationalHybrid pay, in BigRationalHybrid paz,
            in BigRationalHybrid pbx, in BigRationalHybrid pby, in BigRationalHybrid pbz,
            in BigRationalHybrid pcx, in BigRationalHybrid pcy, in BigRationalHybrid pcz,
            in BigRationalHybrid pdx, in BigRationalHybrid pdy, in BigRationalHybrid pdz)
        {
            // Int32 coordinate differences need at most 33 bits. The cubic
            // determinant then fits Int128; arbitrary Int64 coordinates do not.
            if (pax.IsInt32 && pay.IsInt32 && paz.IsInt32 &&
                pbx.IsInt32 && pby.IsInt32 && pbz.IsInt32 &&
                pcx.IsInt32 && pcy.IsInt32 && pcz.IsInt32 &&
                pdx.IsInt32 && pdy.IsInt32 && pdz.IsInt32)
            {
                Int128 adx = (Int128)pax.value - pdx.value;
                Int128 bdx = (Int128)pbx.value - pdx.value;
                Int128 cdx = (Int128)pcx.value - pdx.value;
                Int128 ady = (Int128)pay.value - pdy.value;
                Int128 bdy = (Int128)pby.value - pdy.value;
                Int128 cdy = (Int128)pcy.value - pdy.value;
                Int128 adz = (Int128)paz.value - pdz.value;
                Int128 bdz = (Int128)pbz.value - pdz.value;
                Int128 cdz = (Int128)pcz.value - pdz.value;

                Int128 bdxcdy = bdx * cdy;
                Int128 cdxbdy = cdx * bdy;
                Int128 cdxady = cdx * ady;
                Int128 adxcdy = adx * cdy;
                Int128 bdxady = bdx * ady;
                Int128 adxbdy = adx * bdy;

                Int128 left = adz * (bdxcdy - cdxbdy) + bdz * (cdxady - adxcdy);
                Int128 right = cdz * (bdxady - adxbdy);
                Int128 det = left - right;
                if (det > 0) return 1;
                if (det < 0) return -1;
                return 0;
            }

            // Integer bounds may prove a nonzero sign without constructing the
            // full rational determinant. Uncertain or out-of-range cases fall
            // through to arbitrary precision; geometry is never quantized here.
            if (TrySignOfOrient3DIntegerBounds(
                pax, pay, paz, pbx, pby, pbz, pcx, pcy, pcz, pdx, pdy, pdz, out int boundedSign))
                return boundedSign;
            // Clear cases are settled by an error-bounded floating point evaluation.
            if (FloatFilter.TryOrient3DSign(in pax, in pay, in paz, in pbx, in pby, in pbz,
                    in pcx, in pcy, in pcz, in pdx, in pdy, in pdz, out int filteredSign))
                return filteredSign;
            return SignOfOrient3DExact(
                in pax, in pay, in paz, in pbx, in pby, in pbz,
                in pcx, in pcy, in pcz, in pdx, in pdy, in pdz);
        }

        private const int OrientBoundsFractionBits = 20;
        private const long OrientBoundsCoordinateLimit = 1L << 40;

        /// <summary>
        /// Certifies a nonzero orientation using integer bounds only. False
        /// means "unknown", including exact zero; use SignOfOrient3DExact then.
        /// Coordinates and rational values are neither modified nor replaced.
        /// </summary>
        public static bool TrySignOfOrient3DIntegerBounds(
            in BigRationalHybrid pax, in BigRationalHybrid pay, in BigRationalHybrid paz,
            in BigRationalHybrid pbx, in BigRationalHybrid pby, in BigRationalHybrid pbz,
            in BigRationalHybrid pcx, in BigRationalHybrid pcy, in BigRationalHybrid pcz,
            in BigRationalHybrid pdx, in BigRationalHybrid pdy, in BigRationalHybrid pdz,
            out int sign)
        {
            sign = 0;
            if (!TryOrientBoundCoordinate(pax, out long ax) || !TryOrientBoundCoordinate(pay, out long ay) ||
                !TryOrientBoundCoordinate(paz, out long az) || !TryOrientBoundCoordinate(pbx, out long bx) ||
                !TryOrientBoundCoordinate(pby, out long by) || !TryOrientBoundCoordinate(pbz, out long bz) ||
                !TryOrientBoundCoordinate(pcx, out long cx) || !TryOrientBoundCoordinate(pcy, out long cy) ||
                !TryOrientBoundCoordinate(pcz, out long cz) || !TryOrientBoundCoordinate(pdx, out long dx) ||
                !TryOrientBoundCoordinate(pdy, out long dy) || !TryOrientBoundCoordinate(pdz, out long dz))
                return false;

            long adx=ax-dx, ady=ay-dy, adz=az-dz;
            long bdx=bx-dx, bdy=by-dy, bdz=bz-dz;
            long cdx=cx-dx, cdy=cy-dy, cdz=cz-dz;
            Int128 determinant = (Int128)adz*((Int128)bdx*cdy-(Int128)cdx*bdy)
                + (Int128)bdz*((Int128)cdx*ady-(Int128)adx*cdy)
                - (Int128)cdz*((Int128)bdx*ady-(Int128)adx*bdy);

            long max = Math.Max(Math.Max(Math.Abs(adx),Math.Abs(ady)),Math.Abs(adz));
            max = Math.Max(max,Math.Max(Math.Max(Math.Abs(bdx),Math.Abs(bdy)),Math.Abs(bdz)));
            max = Math.Max(max,Math.Max(Math.Max(Math.Abs(cdx),Math.Abs(cdy)),Math.Abs(cdz)));
            Int128 m=max;
            // q=trunc(2^20*x) differs from the exact scaled coordinate by <1.
            // Each coordinate difference therefore has absolute error <2.
            // For each determinant monomial abc, |a|,|b|,|c|<=M:
            // |(a+e)(b+f)(c+g)-abc| <= 6M^2+12M+8.
            // There are six signed monomials, so E=36M^2+72M+48 bounds
            // the total error. Strict comparison alone certifies a sign.
            Int128 error = 36*m*m + 72*m + 48;
            // |q|<=2^40 => M<=2^41. Both 6*M^3 and E fit Int128,
            // including every intermediate operation above. No wrapping occurs.
            if (determinant > error) { sign=1; return true; }
            if (determinant < -error) { sign=-1; return true; }
            return false;
        }

        private static bool TryOrientBoundCoordinate(in BigRationalHybrid coordinate, out long scaled)
        {
            if (coordinate.isLongValue)
            {
                const long limit = OrientBoundsCoordinateLimit >> OrientBoundsFractionBits;
                if (coordinate.value < -limit || coordinate.value > limit)
                { scaled=0; return false; }
                scaled=coordinate.value << OrientBoundsFractionBits;
                return true;
            }
            if (coordinate.rationalValue != null &&
                coordinate.rationalValue.Value.FastNumerator.TryGetInt64(out long smallNumerator) &&
                coordinate.rationalValue.Value.FastDenominator.TryGetInt64(out long smallDenominator) &&
                smallDenominator > 0)
            {
                Int128 smallQuotient = ((Int128)smallNumerator << OrientBoundsFractionBits) / smallDenominator;
                if (smallQuotient < -OrientBoundsCoordinateLimit || smallQuotient > OrientBoundsCoordinateLimit)
                { scaled = 0; return false; }
                scaled = (long)smallQuotient;
                return true;
            }
            GetFastNumDenom(coordinate, out var numerator, out var denominator);
            // Division truncates toward zero, for either sign.
            // This gives an exact error bound even for thousand-bit rationals.
            var quotient = numerator * new FastBigInteger(1L << OrientBoundsFractionBits) / denominator;
            if (!quotient.TryGetInt64(out long q) || q < -OrientBoundsCoordinateLimit || q > OrientBoundsCoordinateLimit)
            { scaled = 0; return false; }
            scaled = q;
            return true;
        }

        /// <summary>
        /// Compatibility entry point. Uses the integer-only certified bounds;
        /// no floating-point conversion or heuristic error estimate is used.
        /// </summary>
        [Obsolete("Use TrySignOfOrient3DIntegerBounds; this compatibility method also uses integer bounds.")]
        public static bool TrySignOfOrient3DDoubleFilter(
            in BigRationalHybrid pax, in BigRationalHybrid pay, in BigRationalHybrid paz,
            in BigRationalHybrid pbx, in BigRationalHybrid pby, in BigRationalHybrid pbz,
            in BigRationalHybrid pcx, in BigRationalHybrid pcy, in BigRationalHybrid pcz,
            in BigRationalHybrid pdx, in BigRationalHybrid pdy, in BigRationalHybrid pdz,
            out int sign)
        {
            return TrySignOfOrient3DIntegerBounds(
                pax, pay, paz, pbx, pby, pbz, pcx, pcy, pcz, pdx, pdy, pdz, out sign);
        }

        /// <summary>Exact determinant sign. Same scaling as the rational determinant; zero stays zero.</summary>
        public static int SignOfOrient3DExact(
            in BigRationalHybrid pax, in BigRationalHybrid pay, in BigRationalHybrid paz,
            in BigRationalHybrid pbx, in BigRationalHybrid pby, in BigRationalHybrid pbz,
            in BigRationalHybrid pcx, in BigRationalHybrid pcy, in BigRationalHybrid pcz,
            in BigRationalHybrid pdx, in BigRationalHybrid pdy, in BigRationalHybrid pdz)
        {
            // Clear each coordinate column by its positive least common
            // denominator. This scales the determinant by a positive factor,
            // preserving its exact sign without multiplying denominators anew
            // at every subtraction, minor and sum.
            ScaleCoordinateDifferences(pax, pbx, pcx, pdx, out var ax, out var bx, out var cx);
            ScaleCoordinateDifferences(pay, pby, pcy, pdy, out var ay, out var by, out var cy);
            ScaleCoordinateDifferences(paz, pbz, pcz, pdz, out var az, out var bz, out var cz);
            return (az * (bx * cy - cx * by) + bz * (cx * ay - ax * cy)
                - cz * (bx * ay - ax * by)).Sign;
        }

        private static void ScaleCoordinateDifferences(
            in BigRationalHybrid a, in BigRationalHybrid b,
            in BigRationalHybrid c, in BigRationalHybrid d,
            out FastBigInteger ax, out FastBigInteger bx, out FastBigInteger cx)
        {
            GetFastNumDenom(a, out var an, out var ad);
            GetFastNumDenom(b, out var bn, out var bd);
            GetFastNumDenom(c, out var cn, out var cd);
            GetFastNumDenom(d, out var dn, out var dd);
            // Equal denominators cancel. Unit denominators are the long coordinates.
            if ((ad.IsUnit && bd.IsUnit && cd.IsUnit && dd.IsUnit) || (ad == bd && ad == cd && ad == dd))
            {
                ax = an - dn;
                bx = bn - dn;
                cx = cn - dn;
                return;
            }
            var common = LeastCommonMultiple(LeastCommonMultiple(ad, bd), LeastCommonMultiple(cd, dd));
            var origin = dn * (common / dd);
            ax = an * (common / ad) - origin;
            bx = bn * (common / bd) - origin;
            cx = cn * (common / cd) - origin;
        }

        private static FastBigInteger LeastCommonMultiple(in FastBigInteger x, in FastBigInteger y)
        {
            if (x == y || y.IsUnit) return x;
            if (x.IsUnit) return y;
            return x / FastBigInteger.GreatestCommonDivisor(x, y) * y;
        }

        /// <summary>Exact floor and ceiling of a value whose numerator and denominator fit Int64; false otherwise.</summary>
        private static bool TryIntegerBounds(in BigRationalHybrid v, out long floor, out long ceiling)
        {
            if (v.isLongValue || v.rationalValue == null)
            {
                floor = ceiling = v.value;
                return true;
            }
            return v.rationalValue.TryGetIntegerBounds(out floor, out ceiling);
        }

        /// <summary>
        /// True when [seg0,seg1] and [t0,t1,t2] are separated on one axis (1D AABB disjoint).
        /// Uses long arithmetic when all five values are on the long fast path.
        /// </summary>
        public static bool AxisSeparated(
            in BigRationalHybrid seg0, in BigRationalHybrid seg1,
            in BigRationalHybrid t0, in BigRationalHybrid t1, in BigRationalHybrid t2)
        {
            if (seg0.isLongValue && seg1.isLongValue &&
                t0.isLongValue && t1.isLongValue && t2.isLongValue)
            {
                long segMin = seg0.value <= seg1.value ? seg0.value : seg1.value;
                long segMax = seg0.value >= seg1.value ? seg0.value : seg1.value;
                long triMin = t0.value;
                if (t1.value < triMin) triMin = t1.value;
                if (t2.value < triMin) triMin = t2.value;
                long triMax = t0.value;
                if (t1.value > triMax) triMax = t1.value;
                if (t2.value > triMax) triMax = t2.value;
                return segMax < triMin || segMin > triMax;
            }

            // Integer enclosures [floor, ceil] of small rationals decide almost every
            // call without cross-multiplying; ambiguous ones use the exact compare below.
            if (TryIntegerBounds(seg0, out long s0Lo, out long s0Hi) && TryIntegerBounds(seg1, out long s1Lo, out long s1Hi) &&
                TryIntegerBounds(t0, out long t0Lo, out long t0Hi) && TryIntegerBounds(t1, out long t1Lo, out long t1Hi) &&
                TryIntegerBounds(t2, out long t2Lo, out long t2Hi))
            {
                long segMinLo = Math.Min(s0Lo, s1Lo), segMinHi = Math.Min(s0Hi, s1Hi);
                long segMaxLo = Math.Max(s0Lo, s1Lo), segMaxHi = Math.Max(s0Hi, s1Hi);
                long triMinLo = Math.Min(Math.Min(t0Lo, t1Lo), t2Lo), triMinHi = Math.Min(Math.Min(t0Hi, t1Hi), t2Hi);
                long triMaxLo = Math.Max(Math.Max(t0Lo, t1Lo), t2Lo), triMaxHi = Math.Max(Math.Max(t0Hi, t1Hi), t2Hi);
                if (segMaxHi < triMinLo || segMinLo > triMaxHi) return true;
                if (segMaxLo >= triMinHi && segMinHi <= triMaxLo) return false;
            }

            var segMinR = Min(seg0, seg1);
            var segMaxR = Max(seg0, seg1);
            var triMinR = Min(Min(t0, t1), t2);
            var triMaxR = Max(Max(t0, t1), t2);
            return segMaxR.CompareTo(triMinR) < 0 || segMinR.CompareTo(triMaxR) > 0;
        }

        /// <summary>
        /// Exact sign of px*nx + py*ny + pz*nz + offset (signed distance to plane ax+by+cz+d=0 in hybrid form).
        /// Otherwise computes the full sum once; if <paramref name="rationalSumWasReturned"/> is true,
        /// <paramref name="rationalSum"/> equals that value (avoids recomputation e.g. in <c>Trim</c>).
        /// </summary>
        public static int SignOfPlaneDistance(
            in BigRationalHybrid px, in BigRationalHybrid nx,
            in BigRationalHybrid py, in BigRationalHybrid ny,
            in BigRationalHybrid pz, in BigRationalHybrid nz,
            in BigRationalHybrid offset,
            out bool rationalSumWasReturned,
            out BigRationalHybrid rationalSum)
        {
            rationalSum = px * nx + py * ny + pz * nz + offset;
            rationalSumWasReturned = true;
            return rationalSum.Sign();
        }

        /// <summary>Exact sign of ax*bx + ay*by + az*bz (same as <see cref="Rat3Hybrid.Dot"/> then <see cref="Sign"/>).</summary>
        public static int SignOfDot3(
            in BigRationalHybrid ax, in BigRationalHybrid bx,
            in BigRationalHybrid ay, in BigRationalHybrid by,
            in BigRationalHybrid az, in BigRationalHybrid bz)
        {
            // Three arbitrary Int64 products can overflow Int128 when summed.
            // Int32 products are bounded; wider values use the exact scaled sum.
            if (ax.IsInt32 && bx.IsInt32 && ay.IsInt32 && by.IsInt32 && az.IsInt32 && bz.IsInt32)
            {
                Int128 s = (Int128)ax.value * bx.value;
                s += (Int128)ay.value * by.value;
                s += (Int128)az.value * bz.value;
                if (s > 0) return 1;
                if (s < 0) return -1;
                return 0;
            }

            return SignOfScaledSum(
                ax, bx, ay, by, az, bz);
        }

        /// <summary>Exact sign of ax*by - ay*bx.</summary>
        public static int SignOf2D(
            in BigRationalHybrid ax, in BigRationalHybrid ay,
            in BigRationalHybrid bx, in BigRationalHybrid by)
        {
            if (ax.IsInt32 && ay.IsInt32 && bx.IsInt32 && by.IsInt32)
            {
                Int128 determinant = (Int128)ax.value * by.value - (Int128)ay.value * bx.value;
                if (determinant > 0) return 1;
                if (determinant < 0) return -1;
                return 0;
            }
            GetFastNumDenom(ax, out var axn, out var axd);
            GetFastNumDenom(ay, out var ayn, out var ayd);
            GetFastNumDenom(bx, out var bxn, out var bxd);
            GetFastNumDenom(by, out var byn, out var byd);
            var common = LeastCommonMultiple(LeastCommonMultiple(axd, ayd), LeastCommonMultiple(bxd, byd));
            var sax = Scale(axn, axd, common);
            var say = Scale(ayn, ayd, common);
            var sbx = Scale(bxn, bxd, common);
            var sby = Scale(byn, byd, common);
            return (sax * sby - say * sbx).Sign;
        }

        /// <summary>Exact sign of (u Ã— v) Â· (p Ã— q). A positive common denominator scale does not change it.</summary>
        public static int SignOfCrossDot(
            in BigRationalHybrid ux, in BigRationalHybrid uy, in BigRationalHybrid uz,
            in BigRationalHybrid vx, in BigRationalHybrid vy, in BigRationalHybrid vz,
            in BigRationalHybrid px, in BigRationalHybrid py, in BigRationalHybrid pz,
            in BigRationalHybrid qx, in BigRationalHybrid qy, in BigRationalHybrid qz)
        {
            GetFastNumDenom(ux, out var unx, out var udx);
            GetFastNumDenom(uy, out var uny, out var udy);
            GetFastNumDenom(uz, out var unz, out var udz);
            GetFastNumDenom(vx, out var vnx, out var vdx);
            GetFastNumDenom(vy, out var vny, out var vdy);
            GetFastNumDenom(vz, out var vnz, out var vdz);
            GetFastNumDenom(px, out var pnx, out var pdx);
            GetFastNumDenom(py, out var pny, out var pdy);
            GetFastNumDenom(pz, out var pnz, out var pdz);
            GetFastNumDenom(qx, out var qnx, out var qdx);
            GetFastNumDenom(qy, out var qny, out var qdy);
            GetFastNumDenom(qz, out var qnz, out var qdz);
            var common = udx;
            common = LeastCommonMultiple(common, udy);
            common = LeastCommonMultiple(common, udz);
            common = LeastCommonMultiple(common, vdx);
            common = LeastCommonMultiple(common, vdy);
            common = LeastCommonMultiple(common, vdz);
            common = LeastCommonMultiple(common, pdx);
            common = LeastCommonMultiple(common, pdy);
            common = LeastCommonMultiple(common, pdz);
            common = LeastCommonMultiple(common, qdx);
            common = LeastCommonMultiple(common, qdy);
            common = LeastCommonMultiple(common, qdz);
            var uxs = Scale(unx, udx, common);
            var uys = Scale(uny, udy, common);
            var uzs = Scale(unz, udz, common);
            var vxs = Scale(vnx, vdx, common);
            var vys = Scale(vny, vdy, common);
            var vzs = Scale(vnz, vdz, common);
            var pxs = Scale(pnx, pdx, common);
            var pys = Scale(pny, pdy, common);
            var pzs = Scale(pnz, pdz, common);
            var qxs = Scale(qnx, qdx, common);
            var qys = Scale(qny, qdy, common);
            var qzs = Scale(qnz, qdz, common);
            var cx = uys * vzs - uzs * vys;
            var cy = uzs * vxs - uxs * vzs;
            var cz = uxs * vys - uys * vxs;
            var dx = pys * qzs - pzs * qys;
            var dy = pzs * qxs - pxs * qzs;
            var dz = pxs * qys - pys * qxs;
            return (cx * dx + cy * dy + cz * dz).Sign;
        }

        private static int SignOfScaledSum(
            in BigRationalHybrid ax, in BigRationalHybrid bx,
            in BigRationalHybrid ay, in BigRationalHybrid by,
            in BigRationalHybrid az, in BigRationalHybrid bz)
        {
            GetFastNumDenom(ax, out var axn, out var axd);
            GetFastNumDenom(bx, out var bxn, out var bxd);
            GetFastNumDenom(ay, out var ayn, out var ayd);
            GetFastNumDenom(by, out var byn, out var byd);
            GetFastNumDenom(az, out var azn, out var azd);
            GetFastNumDenom(bz, out var bzn, out var bzd);
            var common = LeastCommonMultiple(
                LeastCommonMultiple(LeastCommonMultiple(axd, bxd), LeastCommonMultiple(ayd, byd)),
                LeastCommonMultiple(azd, bzd));
            return (Scale(axn, axd, common) * Scale(bxn, bxd, common)
                + Scale(ayn, ayd, common) * Scale(byn, byd, common)
                + Scale(azn, azd, common) * Scale(bzn, bzd, common)).Sign;
        }

        private static FastBigInteger Scale(in FastBigInteger numerator, in FastBigInteger denominator, in FastBigInteger common)
        {
            if (denominator == common) return numerator;
            return numerator * (common / denominator);
        }

        /// <summary>
        /// Splits a finite double into signed significand and exponent: value = significand * 2^exponent.
        /// </summary>
        private static void DecomposeDouble(double value, out long significand, out int exponent)
        {
            if (!double.IsFinite(value))
                throw new ArgumentException("Argument must be a finite number.", nameof(value));
            long bits = BitConverter.DoubleToInt64Bits(value);
            int exponentBits = (int)((bits >> 52) & 0x7ff);
            long mantissa = bits & 0xfffffffffffffL;
            if (exponentBits == 0)
                exponent = -1074;
            else
            {
                mantissa |= 1L << 52;
                exponent = exponentBits - 1075;
            }
            significand = bits < 0 ? -mantissa : mantissa;
        }

        /// <summary>
        /// The double nearest (as <see cref="ToDouble"/> rounds) to the exact value of
        /// <c>a * wx + b * wy + c * wz</c>, where the weights share one denominator, as barycentric
        /// weights of a triangle do. All three terms are put over that denominator and a power of
        /// two, so no greatest common divisors are needed until the single final reduction.
        /// Returns false (and nothing is computed) when the weights do not share a denominator.
        /// </summary>
        public static bool TryExactWeightedSum(double a, double b, double c,
            in BigRationalHybrid wx, in BigRationalHybrid wy, in BigRationalHybrid wz, out double result)
        {
            result = 0;
            GetFastNumDenom(wx, out var nx, out var denominator);
            GetFastNumDenom(wy, out var ny, out var dy);
            GetFastNumDenom(wz, out var nz, out var dz);
            if (denominator != dy || denominator != dz)
                return false;

            DecomposeDouble(a, out long ma, out int ea);
            DecomposeDouble(b, out long mb, out int eb);
            DecomposeDouble(c, out long mc, out int ec);
            // The lowest exponent of the non-zero terms is the shared power of two.
            int lowest = int.MaxValue;
            if (ma != 0) lowest = Math.Min(lowest, ea);
            if (mb != 0) lowest = Math.Min(lowest, eb);
            if (mc != 0) lowest = Math.Min(lowest, ec);
            if (lowest == int.MaxValue)
                return true; // all three are zero

            FastBigInteger Term(long m, int e, in FastBigInteger weight)
            {
                if (m == 0) return default;
                var product = new FastBigInteger(m) * weight;
                return e == lowest ? product : product * FastBigInteger.PowerOfTwo(e - lowest);
            }

            FastBigInteger numerator = Term(ma, ea, nx) + Term(mb, eb, ny) + Term(mc, ec, nz);
            FastBigInteger totalDenominator = denominator;
            if (lowest >= 0)
                numerator *= FastBigInteger.PowerOfTwo(lowest);
            else
                totalDenominator *= FastBigInteger.PowerOfTwo(-lowest);

            Rat sum = Rat.FromFraction(numerator, totalDenominator);
            sum.Simplify();
            // Same conversion as Simplify followed by ToDouble on a hybrid value: integers that
            // fit a long take the long path, everything else the rational conversion.
            result = sum.FastDenominator.IsUnit && sum.FastNumerator.TryGetInt64(out long integer)
                ? integer
                : (double)sum;
            return true;
        }

        private static void GetFastNumDenom(in BigRationalHybrid x, out FastBigInteger n, out FastBigInteger d)
        {
            if (x.isLongValue || x.rationalValue == null)
            {
                n = new FastBigInteger(x.value);
                d = new FastBigInteger(1);
            }
            else
            {
                n = x.rationalValue.Value.FastNumerator;
                d = x.rationalValue.Value.FastDenominator;
            }
        }

        private Rat GetRationalValue()
        {
            // Reading/comparing a number does not mutate it or allocate a shared
            // wrapper for the long fast path. A default hybrid represents zero.
            return isLongValue || rationalValue == null ? (Rat)value : rationalValue.Value;
        }


        //private static bool WillOverflowAdd(int a, int b)
        //{
        //    long aa = a;
        //    long bb = b;

        //    long result = aa + bb;

        //    return result > int.MaxValue || result < int.MinValue;

        //    //if (a > 0 && b > int.MaxValue - a) return true; // Positive overflow
        //    //if (a < 0 && b < int.MinValue - a) return true; // Negative overflow
        //    //return false;
        //}
        public static bool TryAdd(long a, long b, out long result)
        {
            result = a + b;
            return ((a ^ result) & (b ^ result)) >= 0;
        }

        public static bool TrySubtract(long a, long b, out long result)
        {
            result = a - b;
            return ((a ^ b) & (a ^ result)) >= 0;
        }


        public static BigRationalHybrid operator +(in BigRationalHybrid lhs, in BigRationalHybrid rhs)
        {
            if (lhs.isLongValue && rhs.isLongValue)
            {
                if (TryAdd(lhs.value, rhs.value, out var result))
                    return new BigRationalHybrid(result);
                return new BigRationalHybrid(Rat.FromFraction(
                    new FastBigInteger(lhs.value) + new FastBigInteger(rhs.value),
                    new FastBigInteger(1)));
            }
            if (RationalAllocStats.Enabled)
                Interlocked.Increment(ref RationalAllocStats.OpAddRational);
            return new BigRationalHybrid(lhs.GetRationalValue() + rhs.GetRationalValue());
        }
        public static BigRationalHybrid operator -(in BigRationalHybrid lhs, in BigRationalHybrid rhs)
        {
            if (lhs.isLongValue && rhs.isLongValue)
            {
                if (TrySubtract(lhs.value, rhs.value, out var result))
                    return new BigRationalHybrid(result);
                return new BigRationalHybrid(Rat.FromFraction(
                    new FastBigInteger(lhs.value) - new FastBigInteger(rhs.value),
                    new FastBigInteger(1)));
            }
            if (RationalAllocStats.Enabled)
                Interlocked.Increment(ref RationalAllocStats.OpSubRational);
            return new BigRationalHybrid(lhs.GetRationalValue() - rhs.GetRationalValue());
        }
        public static BigRationalHybrid operator -(in BigRationalHybrid rhs)
        {
            if (rhs.isLongValue)
            {
                if (TrySubtract(0, rhs.value, out var result))
                    return new BigRationalHybrid(result);
                return new BigRationalHybrid(Rat.FromFraction(
                    -new FastBigInteger(rhs.value), new FastBigInteger(1)));
            }
            if (RationalAllocStats.Enabled)
                Interlocked.Increment(ref RationalAllocStats.OpSubRational);
            return new BigRationalHybrid(-rhs.GetRationalValue());
        }

        //private static bool WillOverflowMul(int a, int b)
        //{
        //    long aa = a;
        //    long bb = b;

        //    long result = aa * bb;

        //    return result > int.MaxValue || result < int.MinValue;
        //}
        public static bool TryMultiply(long a, long b, out long result)
        {
            if ((int)a == a && (int)b == b)
            {
                result = a * b;
                return true;
            }

            long high = Math.BigMul(a, b, out result);
            return high == result >> 63;
        }

        public static BigRationalHybrid operator *(in BigRationalHybrid lhs, in BigRationalHybrid rhs)
        {
            if (lhs.isLongValue && rhs.isLongValue)
            {
                if (TryMultiply(lhs.value, rhs.value, out var result))
                    return new BigRationalHybrid(result);
                return new BigRationalHybrid(Rat.FromFraction(
                    new FastBigInteger(lhs.value) * new FastBigInteger(rhs.value),
                    new FastBigInteger(1)));
            }
            if (RationalAllocStats.Enabled)
                Interlocked.Increment(ref RationalAllocStats.OpMulRational);
            return new BigRationalHybrid(lhs.GetRationalValue() * rhs.GetRationalValue());
        }

        private static bool TryDivide(long a, long b, out long result)
        {
            if (b == 0 || (a == long.MinValue && b == -1))
            {
                result = 0;
                return false;
            }

            result = Math.DivRem(a, b, out long remainder);
            return remainder == 0;
        }

        public static BigRationalHybrid operator /(in BigRationalHybrid lhs, in BigRationalHybrid rhs)
        {
            if (lhs.isLongValue && rhs.isLongValue)
            {
                if (TryDivide(lhs.value, rhs.value, out var result))
                    return new BigRationalHybrid(result);
                // Non-exact long/long: build one fraction from the two longs.
                // Avoids materializing two temporary Rat values via GetRationalValue.
                if (rhs.value == 0)
                    throw new DivideByZeroException();
                return new BigRationalHybrid(Rat.FromFraction(
                    new FastBigInteger(lhs.value), new FastBigInteger(rhs.value)));
            }
            if (RationalAllocStats.Enabled)
                Interlocked.Increment(ref RationalAllocStats.OpDivRational);
            return new BigRationalHybrid(lhs.GetRationalValue() / rhs.GetRationalValue());
        }

        public static bool operator ==(in BigRationalHybrid lhs, in BigRationalHybrid rhs)
        {
            if (lhs.isLongValue && rhs.isLongValue)
                return lhs.value == rhs.value;
            return lhs.GetRationalValue() == rhs.GetRationalValue();
        }

        public static bool operator !=(in BigRationalHybrid lhs, in BigRationalHybrid rhs)
        {
            return !(lhs == rhs);
        }

        public static bool operator >(in BigRationalHybrid lhs, in BigRationalHybrid rhs)
        {
            if (lhs.isLongValue && rhs.isLongValue)
                return lhs.value > rhs.value;
            return lhs.GetRationalValue() > rhs.GetRationalValue();
        }

        public static bool operator <(in BigRationalHybrid lhs, in BigRationalHybrid rhs)
        {
            if (lhs.isLongValue && rhs.isLongValue)
                return lhs.value < rhs.value;
            return lhs.GetRationalValue() < rhs.GetRationalValue();
        }

        public static bool operator >=(in BigRationalHybrid lhs, in BigRationalHybrid rhs)
        {
            if (lhs.isLongValue && rhs.isLongValue)
                return lhs.value >= rhs.value;
            return lhs.GetRationalValue() >= rhs.GetRationalValue();
        }

        public static bool operator <=(in BigRationalHybrid lhs, in BigRationalHybrid rhs)
        {
            if (lhs.isLongValue && rhs.isLongValue)
                return lhs.value <= rhs.value;
            return lhs.GetRationalValue() <= rhs.GetRationalValue();
        }

        public override string ToString()
        {
            string s = ToDouble().ToString();
            if (!isLongValue)
            {
                s += " (" + rationalValue.Numerator().ToString() + " / " + rationalValue.Denominator().ToString() + ")";
            }

            if (isSimplified)
                s += "s";

            return s;
        }

        public string DebugString
        {
            get
            {
                if (!isLongValue)
                {
                    return rationalValue.Numerator().ToString() + " / " + rationalValue.Denominator().ToString();
                }

                return value.ToString();
            }
        }

        [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
        public override readonly int GetHashCode()
        {
            // Keep normalized keys on the same direct path as integer keys.
            // The GCD fallback is isolated so it does not inhibit inlining.
            if (isLongValue)
                return value.GetHashCode();
            if (isSimplified)
                return rationalValue.NormalizedHashCode();
            return GetRationalHashCode();
        }

        private readonly int GetRationalHashCode()
        {
            // Equality is by exact value, including unreduced fractions and integers
            // stored as rationals. Normalize local integers only: struct copies can
            // share rationalValue, so hashing must not mutate that wrapper.
            if (rationalValue == null)
                return value.GetHashCode();

            var numerator = rationalValue.Numerator();
            // Rational constructors guarantee a positive denominator. GCD
            // reduction then gives one representation for each exact value.
            // This does NOT cache normalization: an unsimplified value pays for
            // GCD on every hash call. Hot collection paths should Simplify once
            // before insertion/lookup, as geometry deduplication already does.
            var denominator = rationalValue.Denominator();
            if (!isSimplified)
            {
                var gcd = BigInteger.GreatestCommonDivisor(numerator, denominator);
                numerator /= gcd;
                denominator /= gcd;
            }
            if (denominator.IsOne && numerator >= long.MinValue && numerator <= long.MaxValue)
                return ((long)numerator).GetHashCode();
            return HashCode.Combine(new FastBigInteger(numerator).GetHashCode(),
                new FastBigInteger(denominator).GetHashCode());
        }

        // Previously Equals/GetHashCode required callers to Simplify first (checked
        // only in Debug). That protected representation-based hashing, but made
        // IEquatable disagree with == for a rational integer versus a long.
        // Exact comparison plus canonical hashing removes that precondition.
        // Hash collisions between unequal values are valid: collections use this
        // exact comparison to distinguish them. No floating-point conversion is used.
        public bool Equals(BigRationalHybrid other) => this == other;

        public override bool Equals(object obj)
        {
            return obj is BigRationalHybrid other && Equals(other);
        }
    }
}
