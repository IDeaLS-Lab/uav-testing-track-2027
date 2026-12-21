# lemonxiny55 generator container (ICST 2027 UAV Perception Testing Track).
# Pure Python standard library, deterministic given F11_SEED, offline and read-only safe.
FROM python:3.11.18-slim@sha256:ffe4b0c76963e64f05484d74dbb3f67fad1effcf3c5c22c2235f0fafc8a9c98f

RUN useradd -m -u 10001 entrant

WORKDIR /app
COPY generate.py /app/generate.py
USER entrant

ENTRYPOINT ["python", "/app/generate.py"]
