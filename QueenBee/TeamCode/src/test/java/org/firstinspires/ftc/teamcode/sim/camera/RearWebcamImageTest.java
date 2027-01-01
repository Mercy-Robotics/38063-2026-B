package org.firstinspires.ftc.teamcode.sim.camera;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;
import org.firstinspires.ftc.teamcode.io.hardware.BallColorProcessor;
import org.firstinspires.ftc.teamcode.perception.CameraModel;
import org.firstinspires.ftc.teamcode.perception.PixelRules;
import org.junit.Test;
import org.opencv.core.CvType;
import org.opencv.core.Mat;

/** The robot's ball detector on the back webcam's sideways 640 x 480 frames. The mount pose here is made up. */
public class RearWebcamImageTest {
    @Test
    public void aBallIsFoundUprightInASidewaysFrame() {
        CameraModel camera = new CameraModel(480, 640, 822.3, 822.3, 240.0, 320.0, -0.2, 0.1, 0.35, Math.toRadians(15.0),
                Math.PI);
        double[][] colors = {ScenePainter.YELLOW, ScenePainter.RED, ScenePainter.BLUE};
        double[] diameters = {FieldConfig.PIECE_POLLEN_DIAMETER_M, FieldConfig.PIECE_NECTAR_DIAMETER_M,
                FieldConfig.PIECE_NECTAR_DIAMETER_M};
        for (int k = 0; k < 3; k++) {
            for (double range : new double[] {0.9, 1.6, 2.6}) {
                double r = diameters[k] / 2.0;
                double[] uv = new double[2];
                assertTrue(camera.floorToPixel(-0.2 - range, 0.2, r, 0.0, 0.0, 0.0, uv));
                double px = camera.fxPx() * r / camera.depthCs(-0.2 - range, 0.2, r, 0.0, 0.0, 1.0, 0.0);
                Mat frame = new Mat(480, 640, CvType.CV_8UC4);
                for (int row = 0; row < 480; row++) {
                    for (int col = 0; col < 640; col++) {
                        // the camera lies on its side: image right is down, image bottom is the upright left
                        boolean ball = Math.hypot(479 - row - uv[0], col - uv[1]) < px;
                        for (int c = 0; c < 3; c++) {
                            frame.data[(row * 640 + col) * 4 + c] = (byte) (ball ? colors[k][c] : 118);
                        }
                        frame.data[(row * 640 + col) * 4 + 3] = (byte) 255;
                    }
                }
                BallColorProcessor p = new BallColorProcessor(camera);
                p.configure(WebcamOutputs.MODE_BALLS, 10, -1, 0.0, 0.0, 0.0, 0.0);
                p.processFrame(frame, 1_000_000L);
                assertTrue(p.mailbox().poll());
                WebcamInputs out = p.mailbox().read();
                String what = k + " at " + range;
                assertEquals(what, 1, out.count);
                assertEquals(what, PixelRules.classOfMask(k), out.detClass[0]);
                assertEquals(what, uv[0], out.detX[0], 2.0);
                assertEquals(what, uv[1], out.detY[0], 2.0);
            }
        }
    }
}
