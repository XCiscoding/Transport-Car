import pathlib
import shutil
import subprocess
import tempfile
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]
HAL_STUB = """#pragma once
#include <stdint.h>
typedef struct { int unused; } GPIO_TypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
typedef struct { uint32_t Pin, Mode, Pull; } GPIO_InitTypeDef;
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
#define GPIOB ((GPIO_TypeDef *)1)
#define GPIO_PIN_10 (1U << 10)
#define GPIO_MODE_INPUT 0U
#define GPIO_PULLUP 1U
uint32_t HAL_GetTick(void);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *gpio);
"""


class ChassisAppContractTest(unittest.TestCase):
    def test_start_and_stop_in_both_profiles(self):
        """Execute the real application state machine against fake time and peripherals."""
        gcc = shutil.which("gcc")
        self.assertIsNotNone(gcc, "a runnable host GCC is required for the C contract")
        headers = ROOT / "Core" / "Inc"
        profile = (headers / "main.h").read_text(encoding="utf-8")
        for use_mission in (False, True):
            with self.subTest(use_mission=use_mission), tempfile.TemporaryDirectory() as directory:
                temp = pathlib.Path(directory)
                (temp / "stm32f4xx_hal.h").write_text(HAL_STUB, encoding="utf-8")
                selected = profile
                if use_mission:
                    selected = selected.replace(
                        "APP_PROFILE_CHASSIS_SINGLE_SEGMENT 1U",
                        "APP_PROFILE_CHASSIS_SINGLE_SEGMENT 0U",
                    ).replace(
                        "APP_PROFILE_CM_ROUTE_TEST         0U",
                        "APP_PROFILE_CM_ROUTE_TEST         1U",
                    )
                (temp / "main.h").write_text(selected, encoding="utf-8")
                executable = temp / "chassis_app_contract.exe"
                result = subprocess.run(
                    [
                        gcc, "-std=c11", "-Wall", "-Wextra", "-Werror",
                        "-I", str(temp), "-I", str(headers),
                        str(ROOT / "Core" / "Src" / "chassis_app.c"),
                        str(ROOT / "tests" / "chassis_app_contract.c"),
                        "-o", str(executable),
                    ],
                    capture_output=True, text=True, check=False,
                )
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                result = subprocess.run([str(executable)], capture_output=True, text=True, check=False)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
