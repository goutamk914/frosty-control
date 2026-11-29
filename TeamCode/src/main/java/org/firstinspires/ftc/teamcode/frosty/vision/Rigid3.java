package org.firstinspires.ftc.teamcode.frosty.vision;

/**
 * Immutable 3D rigid transform (rotation + translation), used to chain
 * tag-in-field * camera-in-tag * robot-in-camera without hand-written trig in many places.
 * <p>
 * Rotation is a row-major 3x3 matrix. {@link #fromYpr} builds it as
 * R = Rz(yaw) * Ry(pitch) * Rx(roll) (intrinsic Z-Y-X), which matches the FTC SDK's
 * YawPitchRollAngles definition. Units: whatever the caller uses for translation (the
 * frosty code uses inches) and radians for angles.
 * <p>
 * Convention for "A in B": {@code aInB.apply(p)} maps a point from A's frame into B's frame,
 * and {@code aInB.compose(bInC)} is NOT what you want — write {@code bInC.compose(aInB)}
 * (= aInC). {@link #compose} is plain matrix order: this * other.
 */
public final class Rigid3 {

    public static final Rigid3 IDENTITY = new Rigid3(new double[]{1, 0, 0, 0, 1, 0, 0, 0, 1}, 0, 0, 0);

    private final double[] r;   // row-major 3x3
    public final double x, y, z;

    private Rigid3(double[] r, double x, double y, double z) {
        this.r = r;
        this.x = x;
        this.y = y;
        this.z = z;
    }

    /** R = Rz(yaw) Ry(pitch) Rx(roll), translation (x, y, z). */
    public static Rigid3 fromYpr(double yaw, double pitch, double roll, double x, double y, double z) {
        double cy = Math.cos(yaw), sy = Math.sin(yaw);
        double cp = Math.cos(pitch), sp = Math.sin(pitch);
        double cr = Math.cos(roll), sr = Math.sin(roll);
        double[] m = {
                cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
                sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
                -sp, cp * sr, cp * cr
        };
        return new Rigid3(m, x, y, z);
    }

    /** Build from an explicit row-major rotation matrix (must be orthonormal). */
    public static Rigid3 fromMatrix(double[] rowMajor3x3, double x, double y, double z) {
        if (rowMajor3x3.length != 9) throw new IllegalArgumentException("need 9 entries");
        return new Rigid3(rowMajor3x3.clone(), x, y, z);
    }

    /** this * other: apply other first, then this. */
    public Rigid3 compose(Rigid3 o) {
        double[] m = new double[9];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                m[i * 3 + j] = r[i * 3] * o.r[j] + r[i * 3 + 1] * o.r[3 + j] + r[i * 3 + 2] * o.r[6 + j];
        double[] t = apply(o.x, o.y, o.z);
        return new Rigid3(m, t[0], t[1], t[2]);
    }

    public Rigid3 inverse() {
        double[] m = {r[0], r[3], r[6], r[1], r[4], r[7], r[2], r[5], r[8]};   // transpose
        double ix = -(m[0] * x + m[1] * y + m[2] * z);
        double iy = -(m[3] * x + m[4] * y + m[5] * z);
        double iz = -(m[6] * x + m[7] * y + m[8] * z);
        return new Rigid3(m, ix, iy, iz);
    }

    /** Transform a point. */
    public double[] apply(double px, double py, double pz) {
        return new double[]{
                r[0] * px + r[1] * py + r[2] * pz + x,
                r[3] * px + r[4] * py + r[5] * pz + y,
                r[6] * px + r[7] * py + r[8] * pz + z
        };
    }

    /** Heading of this frame's +X axis projected onto the horizontal plane (radians, CCW). */
    public double yaw() {
        return Math.atan2(r[3], r[0]);
    }

    /** Rotation matrix entry (row, col). */
    public double rot(int row, int col) {
        return r[row * 3 + col];
    }

    public boolean isFinite() {
        for (double v : r) if (Double.isNaN(v) || Double.isInfinite(v)) return false;
        return !Double.isNaN(x + y + z) && !Double.isInfinite(x + y + z);
    }
}
