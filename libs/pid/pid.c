/*
 *****************************************************************************
 * File: pid.c
 * Author: Jack Cairns
 * Date: 05-07-2026
 * Brief: PID controller maths: proportional, clamped integral, filtered derivative.
 *****************************************************************************
 */

#include "pid.h"

#include "common_functions.h"

void pid_init_params(struct pid_parameters_t *params, float kp, float kd, float ki,
                     float dtermAlpha)
{
    params->divLimit = PID_DIV_LIMIT;
    params->intLimit = PID_INT_LIMIT;
    params->kp = kp;
    params->kd = kd;
    params->ki = ki;
    params->dtermAlpha = dtermAlpha;
}

float pid_update(const struct pid_parameters_t *params, struct pid_result_t *pid, float ref,
                 float actual, float dt)
{
    // Calculate Error
    float error = ref - actual;

    // P - Term
    pid->proportional = params->kp * error;

    // I - Term
    pid->intergral =
        constrainf(pid->intergral + params->ki * error * dt, -params->intLimit, params->intLimit);

    // D (on measurement, so setpoint steps don't kick it)
    if (pid->primed) {
        float rawDerivative = constrainf(-params->kd * (actual - pid->lastMeasurement) / dt,
                                         -params->divLimit, params->divLimit);
        pid->derivative += params->dtermAlpha * (rawDerivative - pid->derivative);
    }

    // Update state
    pid->lastMeasurement = actual;
    pid->primed = 1;

    return pid->proportional + pid->intergral + pid->derivative;
}

void pid_reset(struct pid_result_t *pid)
{
    if (pid) {
        pid->proportional = 0.0f;
        pid->intergral = 0.0f;
        pid->derivative = 0.0f;
        pid->lastMeasurement = 0.0f;
        pid->primed = 0;
    }
}
