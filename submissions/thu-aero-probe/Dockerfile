# thu-aero-probe: Physics-Guided Multi-Mechanism 3D UAV Scenario Generator
# IEEE ICST 2027 UAV Perception Testing Track
# Author: Junhao Chen (@yisuanwang), SIGS, Tsinghua University
#
# Runtime contract:
#   in   F11_SEED, F11_N from environment
#   out  /out/submission.json (byte-identical for the same F11_SEED)
#   exit 0
#
# Zero third-party Python dependencies (pure Python 3.11 standard library):
# runs deterministically in < 0.05 s with < 25 MB RAM under --network none
# and --read-only root filesystem.
FROM python:3.11-slim

RUN useradd -m -u 10001 entrant

WORKDIR /app
COPY generate.py /app/generate.py
USER entrant

ENTRYPOINT ["python", "/app/generate.py"]
