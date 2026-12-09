#include <algorithm>

extern "C" {

typedef struct {
    double kp;
    double ki;
    double kd;
    double max_out;
    double integral;
    double prev_error;
} PIDState;

void pid_init(PIDState* s, double kp, double ki, double kd, double max_out) {
    s->kp = kp;
    s->ki = ki;
    s->kd = kd;
    s->max_out = max_out;
    s->integral = 0.0;
    s->prev_error = 0.0;
}

void pid_reset(PIDState* s) {
    s->integral = 0.0;
    s->prev_error = 0.0;
}

double pid_update(PIDState* s, double error, double dt) {
    if (dt <= 0.0) {
        return 0.0;
    }
    s->integral = std::clamp(s->integral + error * dt, -s->max_out, s->max_out);
    double derivative = (error - s->prev_error) / dt;
    s->prev_error = error;
    double output = s->kp * error + s->ki * s->integral + s->kd * derivative;
    return std::clamp(output, -s->max_out, s->max_out);
}

}  // extern "C"
