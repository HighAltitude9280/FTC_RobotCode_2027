package org.firstinspires.ftc.teamcode.opmodes.teleOp;

import org.firstinspires.ftc.teamcode.commands.fic.FicAutoShoot;
import org.firstinspires.ftc.teamcode.subsystems.limelight.Limelight;

/** TeleOp's vision adapter uses AutoShoot's CELL selection, tag calibration and turn law. */
final class FicTeleOpAim {
    private final Limelight camera;
    private final int[] tagsA;
    private final int[] tagsB;
    private FicAutoShoot.Cell target = FicAutoShoot.Cell.AUTO;

    /** {@code cell}: the CELL to aim at (A = SHOOT_SECOND's, far half; B = SHOOT_FIRST's, audience half), AUTO = the raised one. */
    FicTeleOpAim(Limelight camera, boolean blue, FicAutoShoot.Cell cell) {
        target = cell;
        this.camera = camera;
        tagsA = blue ? FicAutoShoot.BLUE_TAGS_A : FicAutoShoot.RED_TAGS_A;
        tagsB = blue ? FicAutoShoot.BLUE_TAGS_B : FicAutoShoot.RED_TAGS_B;
    }

    double errorDeg() {
        if (target == FicAutoShoot.Cell.AUTO) {
            double a = meanTy(tagsA);
            double b = meanTy(tagsB);
            if (a < FicAutoShoot.RAISED_TY_DEG && (Double.isNaN(b) || a <= b)) {
                target = FicAutoShoot.Cell.A;
            } else if (b < FicAutoShoot.RAISED_TY_DEG || !Double.isNaN(a)) {
                target = FicAutoShoot.Cell.B;
            } else if (!Double.isNaN(b)) {
                target = FicAutoShoot.Cell.A;
            } else {
                return Double.NaN;
            }
        }
        double sum = 0;
        int count = 0;
        for (int[] tags : new int[][]{tagsA, tagsB}) {
            for (int id : tags) {
                double error = camera.tagTxDeg(id) - FicAutoShoot.aimTxDeg(target == FicAutoShoot.Cell.A, id);
                if (Double.isFinite(error)) {
                    sum += error;
                    count++;
                }
            }
        }
        return count == 0 ? Double.NaN : sum / count;
    }

    static double turn(double error) {
        if (Math.abs(error) <= FicAutoShoot.TX_TOL_DEG) return 0;
        double turn = FicAutoShoot.TURN_SIGN * FicAutoShoot.TURN_KP * error;
        return Math.copySign(Math.min(FicAutoShoot.TURN_MAX, Math.max(FicAutoShoot.TURN_MIN, Math.abs(turn))), turn);
    }

    private double meanTy(int[] tags) {
        double sum = 0;
        int count = 0;
        for (int id : tags) {
            double ty = camera.tagTyDeg(id);
            if (Double.isFinite(ty)) {
                sum += ty;
                count++;
            }
        }
        return count == 0 ? Double.NaN : sum / count;
    }
}
