# CanopyStrike27 — Deterministic Physics-Driven Scenario Generator for ICST 2027 UAV Perception Testing Track
# Pure Python 3.11 standard library: zero external packages, zero network, read-only rootfs safe,
# byte-identical output for any fixed F11_SEED.
FROM python:3.11.18-slim@sha256:ffe4b0c76963e64f05484d74dbb3f67fad1effcf3c5c22c2235f0fafc8a9c98f

ENV PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1

RUN useradd -m -u 10001 entrant

WORKDIR /app
COPY generate.py /app/generate.py
COPY physics_portfolio.py /app/physics_portfolio.py
COPY calibrated_priors.json /app/calibrated_priors.json

USER entrant

ENTRYPOINT ["python", "/app/generate.py"]
