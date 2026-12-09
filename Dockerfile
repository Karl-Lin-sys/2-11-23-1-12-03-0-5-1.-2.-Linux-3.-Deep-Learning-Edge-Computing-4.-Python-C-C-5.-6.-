FROM python:3.12-slim

RUN apt-get update && apt-get install -y --no-install-recommends g++ make \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /app
COPY . .

RUN make -C cpp

CMD ["sh", "-c", "python -m unittest discover -s tests -v && python -m src.benchmark_rubric"]
