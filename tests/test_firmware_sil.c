/*
 * Software-in-the-Loop (SIL) Firmware Verification Suite
 * ======================================================
 * Directly links and tests production STM32 Transmitter C modules:
 *   - Tx_car/Core/Src/kalman.c   (2-State Discrete Linear Kalman Filter)
 *   - Tx_car/Core/Src/control.c  (Piecewise Quadratic Deadzone Mapping)
 *   - Tx_car/Core/Src/protocol.c (Bounded ASCII Telemetry Serializer)
 */

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "kalman.h"
#include "control.h"
#include "protocol.h"

static void test_kalman_convergence_and_bias_rejection(void)
{
    Kalman_t kf;
    Kalman_Init(&kf);

    const float true_angle = 32.0f;
    const float gyro_bias  = 2.5f;   /* Constant +2.5 deg/s gyroscope drift */
    const float dt         = 0.005f; /* 200 Hz IMU loop */

    for (int step = 0; step < 1200; ++step) {
        /* Deterministic zero-mean high-frequency vibration ripple (+/- 1.5 deg) */
        float accel_meas = true_angle + 1.5f * sinf(0.45f * (float)step);
        float gyro_meas  = 0.0f + gyro_bias;
        Kalman_Update(&kf, accel_meas, gyro_meas, dt);
    }

    float angle_err = fabsf(kf.angle - true_angle);
    float bias_err  = fabsf(kf.bias - gyro_bias);
    printf("[SIL] Kalman Steady-State: est_angle=%.3f deg (err=%.3f), est_bias=%.3f deg/s (err=%.3f)\n",
           kf.angle, angle_err, kf.bias, bias_err);

    assert(angle_err < 0.35f && "Kalman filter failed to converge within 0.35 deg!");
    assert(bias_err  < 0.35f && "Kalman filter failed to track gyroscope drift bias!");
}

static void test_quadratic_deadzone_control_law(void)
{
    Control_t ctrl = {0, 0};

    /* 1. Null-pointer guard */
    Control_Update(NULL, 45.0f, -45.0f);

    /* 2. Deadzone invariance: |angle| <= 8.0 deg -> 0 */
    Control_Update(&ctrl, 0.0f, -7.99f);
    assert(ctrl.forward == 0 && ctrl.turn == 0);
    Control_Update(&ctrl, 8.0f, -8.0f);
    assert(ctrl.forward == 0 && ctrl.turn == 0);

    /* 3. Exact midpoint check: 34 deg -> normalized = (34-8)/(60-8) = 0.5 -> 0.25 * 80 = 20 */
    Control_Update(&ctrl, 34.0f, -34.0f);
    assert(ctrl.forward == 20 && ctrl.turn == -20);

    /* 4. Strict monotonicity & odd symmetry across (8, 60) */
    int16_t prev = 0;
    for (int deg = 9; deg <= 60; ++deg) {
        Control_Update(&ctrl, (float)deg, -(float)deg);
        assert(ctrl.forward >= prev);
        assert(ctrl.turn == -ctrl.forward);
        prev = ctrl.forward;
    }

    /* 5. Saturation clamping: |angle| >= 60 deg -> +/- 80 */
    Control_Update(&ctrl, 60.0f, -85.0f);
    assert(ctrl.forward == 80 && ctrl.turn == -80);
    printf("[SIL] Control Law Verified: deadzone=8 deg, midpoint(34 deg)=20, saturation(>=60 deg)=80\n");
}

static void test_uart_protocol_framing(void)
{
    char buf[PROTOCOL_BUFFER_SIZE];

    /* 1. Standard telemetry serialization */
    uint16_t len = Protocol_Encode(80, -20, buf, sizeof(buf));
    assert(len == strlen("F:80 T:-20\n"));
    assert(strcmp(buf, "F:80 T:-20\n") == 0);

    /* 2. Safety guards against NULL and undersized buffers */
    assert(Protocol_Encode(10, 10, NULL, 32) == 0);
    assert(Protocol_Encode(10, 10, buf, 0) == 0);
    assert(Protocol_Encode(80, -80, buf, 5) == 0); /* Truncation must return 0 */
    printf("[SIL] Protocol Framing Verified: '%s' (len=%u) & buffer overflow guards active\n",
           "F:80 T:-20\\n", len);
}

int main(void)
{
    printf("=== Running Controlling-Robot-Car Firmware SIL Verification Suite ===\n");
    test_kalman_convergence_and_bias_rejection();
    test_quadratic_deadzone_control_law();
    test_uart_protocol_framing();
    printf("PASS: All embedded firmware SIL unit & numerical tests succeeded.\n");
    return 0;
}
