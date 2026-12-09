# UAV Edge-Vision & Autonomous Flight Control Demo

A self-contained, reproducible Python project designed for a **15-minute technical interview** demonstrating **Embedded Systems, Linux Edge Computing, Computer Vision, and UAV Autonomous Control** competencies.

## Why This Project? (Objective, Bias-Free Evaluation)
Structured work-sample benchmarks with objective, quantitative metrics (latency, tracking error, failsafe response, and automated tests) reduce subjective hiring biases such as the **Fundamental Attribution Error (FAE)** during short technical interviews.

```mermaid
flowchart LR
    A[Simulated / Edge Camera Frame] --> B[Edge Vision Detector]
    B -->|Target Offset & Confidence| C[PID Flight Controller & Failsafe]
    C -->|Velocity / Attitude Commands| D[UAV Kinematics Simulator]
    D --> E[Objective Telemetry & Rubric]
```

## Key Features
- **Edge Vision (`src/edge_vision.py`)**: Lightweight target/landing-pad detection with configurable Edge Computing latency & confidence thresholds (pure Python + standard library, zero heavy dependencies).
- **UAV Flight Controller (`src/flight_controller.py`)**: Deterministic-loop PID controller with state machine (`IDLE`, `TRACKING`, `LANDING`, `FAILSAFE`) and watchdog timeout handling.
- **15-Minute Interview Benchmark (`src/benchmark_rubric.py`)**: Runs a reproducible closed-loop simulation and prints an objective pass/fail scorecard (p95 latency, RMSE tracking error, failsafe trigger verification).
- **Automated Tests (`tests/test_uav_pipeline.py`)**: Unit tests for PID convergence, vision detection, and failsafe safety.

## Quick Start (15-Minute Demo)

```bash
# 1. Run unit tests
python -m unittest discover -s tests -v

# 2. Run the 15-minute interview benchmark
python -m src.benchmark_rubric
```

## Legal & Compliance Notice (Taiwan)
- **Originality & Copyright**: All code is original and released under the [MIT License](LICENSE), compliant with the Taiwan Copyright Act (著作權法).
- **Privacy**: No personal data (PII) or proprietary company data is included, compliant with the Taiwan Personal Data Protection Act (個人資料保護法).
