import pathlib
import re
import unittest


PROJECT_ROOT = pathlib.Path(__file__).resolve().parents[1]


class CmRouteProfileContractTest(unittest.TestCase):
    """验证厘米路线画像的编译选择、调用链和安全生命周期。"""

    def setUp(self) -> None:
        """读取每项合同所依赖的当前源码。"""
        self.main_h = (PROJECT_ROOT / "Core/Inc/main.h").read_text(encoding="utf-8")
        self.main_c = (PROJECT_ROOT / "Core/Src/main.c").read_text(encoding="utf-8")
        self.app_c = (PROJECT_ROOT / "Core/Modules/app/chassis_app.c").read_text(encoding="utf-8")
        self.mission_h = (
            PROJECT_ROOT / "Core/Modules/app/mission.h"
        ).read_text(encoding="utf-8")
        self.mission_c = (
            PROJECT_ROOT / "Core/Modules/app/mission.c"
        ).read_text(encoding="utf-8")
        self.runner_c = (
            PROJECT_ROOT / "Core/Modules/chassis/chassis_route_runner.c"
        ).read_text(encoding="utf-8")
        self.move_c = (
            PROJECT_ROOT / "Core/Modules/chassis/chassis_move.c"
        ).read_text(encoding="utf-8")
        self.move_h = (
            PROJECT_ROOT / "Core/Modules/chassis/chassis_move.h"
        ).read_text(encoding="utf-8")
        self.route_h = (
            PROJECT_ROOT / "Core/Modules/chassis/chassis_route.h"
        ).read_text(encoding="utf-8")
        self.route_c = (
            PROJECT_ROOT / "Core/Modules/chassis/chassis_route.c"
        ).read_text(encoding="utf-8")
        self.motor_c = (PROJECT_ROOT / "Core/Modules/motor/motor.c").read_text(encoding="utf-8")
        self.heading_h = (
            PROJECT_ROOT / "Core/Modules/chassis/chassis_heading.h"
        ).read_text(encoding="utf-8")
        self.chassis_config_h = (
            PROJECT_ROOT / "Core/Modules/chassis/chassis_config.h"
        ).read_text(encoding="utf-8")
        self.naming_source = "\n".join(
            (PROJECT_ROOT / path).read_text(encoding="utf-8")
            for path in (
                "Core/Modules/chassis/chassis_config.h",
                "Core/Modules/chassis/chassis_distance.h",
                "Core/Modules/chassis/chassis_move.h",
                "Core/Modules/chassis/chassis_route.h",
                "Core/Modules/chassis/chassis_route_runner.h",
                "Core/Inc/main.h",
                "Core/Modules/app/mission.h",
                "Core/Modules/motor/motor.h",
                "Core/Modules/motor/motor_units.h",
                "Core/Modules/chassis/chassis_distance.c",
                "Core/Modules/chassis/chassis_move.c",
                "Core/Modules/chassis/chassis_route.c",
                "Core/Modules/chassis/chassis_route_runner.c",
                "Core/Src/main.c",
                "Core/Modules/app/mission.c",
                "Core/Modules/motor/motor.c",
            )
        )

    def test_exactly_one_profile_and_bench_route_is_selected(self) -> None:
        """默认只编入短程路线试跑档。"""
        values = {
            name: int(value)
            for name, value in re.findall(
                r"#define\s+(APP_PROFILE_[A-Z0-9_]+)\s+([01])U", self.main_h
            )
        }
        self.assertEqual(set(values), {"APP_PROFILE_STEP_TEST", "APP_PROFILE_IMU_SHORT_REGRESSION", "APP_PROFILE_CONSTANT_HEADING_HOLD", "APP_PROFILE_CM_ROUTE_TEST"})
        self.assertEqual(sum(values.values()), 1, values)
        self.assertEqual(values["APP_PROFILE_CM_ROUTE_TEST"], 1)
        self.assertIn("APP_PROFILE_CM_ROUTE_TEST", self.main_h)
        self.assertNotIn("CHASSIS_USE_STEP_BACKEND", self.main_h)

    def test_cm_route_starts_mission_without_vision_gate(self) -> None:
        """纯底盘入口负责IMU、启动和任务推进，不初始化视觉。"""
        runtime = self.main_c.split("int main(void)", 1)[1]
        setup, loop = runtime.split("while (1)", 1)
        self.assertIn("ChassisApp_Init()", setup)
        self.assertIn("ChassisApp_Service();", loop)
        self.assertNotIn("Mission_", runtime)
        self.assertIn("Mission_InitBenchRoute();", self.app_c)
        self.assertNotIn("CHASSIS_START_KEY", self.app_c)
        self.assertIn("Mission_Start();", self.app_c)
        self.assertIn("Mission_Service() == MISSION_IN_PROGRESS", self.app_c)
        self.assertNotIn("Vision_EnableReceiveOnly();", self.app_c)
        self.assertNotIn("Vision_Service();", self.app_c)
        self.assertNotIn("VisionAlign_", self.app_c)
        self.assertNotIn("cm_route_test_plan", self.main_c)
        self.assertNotIn("CmRouteTest_", self.main_c)
        self.assertIn("MISSION_ACTION_MOVE", self.mission_c)
        self.assertIn("MISSION_ACTION_TASK_STOP", self.mission_c)
        plan = self.mission_c.split("route_test_plan[] = {", 1)[1].split("};", 1)[0]
        self.assertNotIn("MISSION_ACTION_QR_WAIT", plan)
        self.assertNotIn("MISSION_ACTION_BALL_OBSERVE", plan)
        self.assertNotIn("MISSION_QR_WAIT_TIMEOUT_MS", self.mission_c)
        self.assertNotIn("Vision_RequestQr", self.mission_c)
        self.assertNotIn("Vision_TakeQrReady", self.mission_c)
        self.assertNotIn("Vision_RequestTarget", self.mission_c)
        self.assertNotIn("Vision_RequestTrack", self.mission_c)
        self.assertNotIn("mission_waiting_qr", self.mission_c)
        self.assertIn("status = Chassis_Service()", self.mission_c)
        self.assertIn("status == CHASSIS_MOVE_FAILED", self.mission_c)
        self.assertIn("MISSION_COMPLETE", self.mission_h)


    def test_cm_route_profile_does_not_own_arm_output(self) -> None:
        """两个底盘入口和任务状态机均不接管机械臂输出。"""
        for source in (self.app_c, self.mission_c):
            self.assertNotIn("ArmTune_", source)
            self.assertNotIn("Pca_", source)

    def test_task_api_is_integer_only_and_keeps_runner_internal(self) -> None:
        """任务层只传整数X/Y/cm，门面再委托既有路线运行器。"""
        move_h = (PROJECT_ROOT / "Core/Modules/chassis/chassis_move.h").read_text(
            encoding="utf-8"
        )
        self.assertIn(
            "Chassis_MoveCm(int16_t x_rpm, int16_t y_rpm,",
            move_h,
        )
        self.assertIn("uint16_t distance_cm", move_h)
        self.assertIn("ChassisRouteRunner_Init(&segment)", self.move_c)
        self.assertNotIn("Motor_", self.move_c)
        self.assertNotIn("HAL_", self.move_c)

    def test_runner_uses_safe_one_shot_lifecycle(self) -> None:
        """运行器必须具有单次运行、超时和统一停车锁存状态。"""
        for state in (
            "CHASSIS_ROUTE_RUNNER_BOOT_SAFE",
            "CHASSIS_ROUTE_RUNNER_STABILIZE",
            "CHASSIS_ROUTE_RUNNER_START_RAMP",
            "CHASSIS_ROUTE_RUNNER_RUN_ONCE",
            "CHASSIS_ROUTE_RUNNER_STOP_LATCHED",
        ):
            self.assertIn(state, self.runner_c)
        self.assertIn("ChassisRouteRunner_Stop(CHASSIS_ROUTE_STOP_COMPLETE)", self.runner_c)
        self.assertIn("ChassisRouteRunner_Stop(CHASSIS_ROUTE_STOP_TIMEOUT)", self.runner_c)
        self.assertIn("Chassis_Stop();", self.runner_c)

    def test_runner_keeps_the_yaw_armed_at_start(self) -> None:
        """厘米直行段必须保持起步Yaw，不能改追绝对0度。"""
        start = self.runner_c.split(
            "static void ChassisRouteRunner_Start(void)", 1
        )[1].split("uint8_t ChassisRouteRunner_Init", 1)[0]
        self.assertIn("ChassisHeading_ArmCurrent()", start)
        self.assertIn("ChassisHeading_Compute(&heading_w)", start)
        self.assertNotIn("ChassisHeading_SetTarget(", start)

    def test_active_heading_gain_changes_only_p(self) -> None:
        """路线回归已实测P基线，保持I/D与安全边界不变。"""
        self.assertIn("#define CHASSIS_HEADING_KP             1.2f", self.heading_h)
        self.assertIn("#define CHASSIS_HEADING_KI             0.0f", self.heading_h)
        self.assertIn("#define CHASSIS_HEADING_KD             0.0f", self.heading_h)
        self.assertIn("#define CHASSIS_HEADING_DEADBAND_DEG   0.55f", self.heading_h)
        self.assertIn("#define CHASSIS_HEADING_LIMIT_RPM     15.0f", self.heading_h)
        self.assertIn("#define CHASSIS_HEADING_HOLD_ERROR_LIMIT_TENTHS 400", self.heading_h)

    def test_user_axis_mapping_uses_matching_internal_channels(self) -> None:
        """用户X/Y坐标分别进入同名内部通道与脉冲投影。"""
        x_positive = self.route_c.split("case CHASSIS_ROUTE_X_POSITIVE:", 1)[1].split(
            "case CHASSIS_ROUTE_X_NEGATIVE:", 1
        )[0]
        y_positive = self.route_c.split("case CHASSIS_ROUTE_Y_POSITIVE:", 1)[1].split(
            "case CHASSIS_ROUTE_Y_NEGATIVE:", 1
        )[0]
        self.assertIn("projection = CHASSIS_DISTANCE_PROJECTION_MIXER_X", x_positive)
        self.assertIn("resolved->internal_vx_rpm = segment->speed_rpm", x_positive)
        self.assertIn("projection = CHASSIS_DISTANCE_PROJECTION_MIXER_Y", y_positive)
        self.assertIn("resolved->internal_vy_rpm = segment->speed_rpm", y_positive)

    def test_active_axis_calibration_is_valid_for_operator_tuning(self) -> None:
        """CAL is an editable source parameter; behavioural C contracts verify conversion."""
        for axis in ("X", "Y"):
            values = re.findall(r"^#define\s+CHASSIS_" + axis + r"_CAL\s+([0-9.eE+-]+)f?\s*$", self.chassis_config_h, re.M)
            self.assertEqual(len(values), 1)
            value = float(values[0])
            self.assertGreaterEqual(value, 0.1)
            self.assertLessEqual(value, 2.0)

    def test_direction_evidence_is_not_a_firmware_permission_system(self) -> None:
        """方向证据留在项目记录；固件只解析合法的XY符号命令。"""
        for removed_name in (
            "Chassis_ProbeXPositiveCm",
            "CHASSIS_ROUTE_PERMISSION_",
            "CHASSIS_PHYSICAL_X_POSITIVE_VERIFIED",
            "CHASSIS_X_POSITIVE_PROBE_AUTHORIZED",
            "APP_PROFILE_CM_ROUTE_X_POSITIVE_PROBE",
            "APP_PROFILE_CM_ROUTE_Y_POSITIVE",
        ):
            self.assertNotIn(removed_name, self.naming_source)

    def test_motor_layer_records_signed_steps_without_owning_xy_semantics(self) -> None:
        """电机层只记录方向脉冲，不得反向依赖路线坐标。"""
        self.assertIn("motor_signed_step_count[index] += motor_command_sign[index]", self.motor_c)
        self.assertIn("int32_t Motor_GetSignedStepCount", self.motor_c)
        self.assertNotIn("CHASSIS_ROUTE_", self.motor_c)

    def test_removed_names_do_not_return(self) -> None:
        """活动接口不得重新引入旧pulse或scale命名。"""
        for removed_name in (
            "APP_PROFILE_ORIGINAL_PULSE_TEST",
            "CHASSIS_USE_DIRECT_PULSE_BACKEND",
            "Motor_GetPulseCount",
            "Motor_GetSignedPulseCount",
            "Motor_ResetPulseCount",
            "Motor_SetPulseLimit",
            "target_translation_pulses",
            "CHASSIS_X_PULSES_PER_CM_SCALE",
            "CHASSIS_Y_PULSES_PER_CM_SCALE",
        ):
            self.assertNotIn(removed_name, self.naming_source)


if __name__ == "__main__":
    unittest.main()
