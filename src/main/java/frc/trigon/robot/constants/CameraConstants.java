package frc.trigon.robot.constants;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import frc.trigon.robot.poseestimation.apriltagcamera.AprilTagCamera;
import frc.trigon.robot.poseestimation.apriltagcamera.AprilTagCameraConstants;
import frc.trigon.robot.poseestimation.robotposeestimator.StandardDeviations;

public class CameraConstants {
    private static final StandardDeviations
            ARDUCAM_APRIL_TAG_CAMERA_STANDARD_DEVIATIONS = new StandardDeviations(
            0.016,
            0.01
    ),
            THRIFTIEST_CAM_APRIL_TAG_CAMERA_STANDARD_DEVIATIONS = new StandardDeviations(
                    0.03,
                    0.005
            );


    public static final Transform3d
            ROBOT_TO_BACK_LEFT_APRIL_TAG_CAMERA = new Transform3d(
                    new Translation3d(
                            -0.356,
                            0.246,
                            0.41525
                    ),
                    new Rotation3d(
                            Units.degreesToRadians(8.956),
                            Units.degreesToRadians(-30),
                            Units.degreesToRadians(180 - 20)
                    )
            ),

            ROBOT_TO_BACK_RIGHT_RIGHT_APRIL_TAG_CAMERA = new Transform3d(
            new Translation3d(
                    -0.356,
                    -0.246,
                    0.41525
            ),
            new Rotation3d(
                    Units.degreesToRadians(8.956),
                    Units.degreesToRadians(-30),
                    Units.degreesToRadians(180 + 20)
            )
    ),

            ROBOT_TO_SIDE_LEFT_APRIL_TAG_CAMERA = new Transform3d(
                    new Translation3d(
                            -0.31892,
                            0.29224,
                            0.22758
                    ),
                    new Rotation3d(
                            Units.degreesToRadians(180),
                            Units.degreesToRadians(-30),
                            Units.degreesToRadians(30)
                    )
            ),
            ROBOT_TO_SIDE_RIGHT_APRIL_TAG_CAMERA = new Transform3d(
                    new Translation3d(
                            -0.31892,
                            -0.29224,
                            0.22758
                    ),
                    new Rotation3d(
                            Units.degreesToRadians(180),
                            Units.degreesToRadians(-30),
                            Units.degreesToRadians(-30)
                    )
            );

    public static final AprilTagCamera
            BACK_LEFT_APRIL_TAG_CAMERA = new AprilTagCamera(
            AprilTagCameraConstants.AprilTagCameraType.PHOTON_CAMERA,
            "BackLeftAprilTagCamera",
            ROBOT_TO_BACK_LEFT_APRIL_TAG_CAMERA,
            ARDUCAM_APRIL_TAG_CAMERA_STANDARD_DEVIATIONS
    ),
            BACK_RIGHT_APRIL_TAG_CAMERA = new AprilTagCamera(
                    AprilTagCameraConstants.AprilTagCameraType.PHOTON_CAMERA,
                    "BackRightAprilTagCamera",
                    ROBOT_TO_BACK_RIGHT_RIGHT_APRIL_TAG_CAMERA,
                    ARDUCAM_APRIL_TAG_CAMERA_STANDARD_DEVIATIONS
            ),
            SIDE_LEFT_APRIL_TAG_CAMERA = new AprilTagCamera(
                    AprilTagCameraConstants.AprilTagCameraType.PHOTON_CAMERA,
                    "SideLeftAprilTagCamera",
                    ROBOT_TO_SIDE_LEFT_APRIL_TAG_CAMERA,
                    THRIFTIEST_CAM_APRIL_TAG_CAMERA_STANDARD_DEVIATIONS
            ),
            SIDE_RIGHT_APRIL_TAG_CAMERA = new AprilTagCamera(
                    AprilTagCameraConstants.AprilTagCameraType.PHOTON_CAMERA,
                    "SideRightAprilTagCamera",
                    ROBOT_TO_SIDE_RIGHT_APRIL_TAG_CAMERA,
                    THRIFTIEST_CAM_APRIL_TAG_CAMERA_STANDARD_DEVIATIONS
            );
}