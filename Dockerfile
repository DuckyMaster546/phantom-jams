FROM python:3.11-slim

LABEL org.opencontainers.image.source="https://github.com/DuckyMaster546/phantom-jams-405"
LABEL org.opencontainers.image.description="Phantom Jams on the 405 — PeMS audit, cut-in-resilient mixed-autonomy control, multi-lane MOBIL benchmarks, and adversarial stress tests"
LABEL org.opencontainers.image.licenses="Apache-2.0"

ENV PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    MPLBACKEND=Agg

WORKDIR /app

COPY requirements.txt .
RUN pip install --no-cache-dir -r requirements.txt

COPY . .

CMD ["pytest", "-q"]
