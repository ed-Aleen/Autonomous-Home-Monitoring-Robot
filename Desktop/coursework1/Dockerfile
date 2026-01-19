FROM python:3.12.3-slim

RUN apt-get update && apt-get install -y --no-install-recommends libgomp1 \
  && rm -rf /var/lib/apt/lists/*

WORKDIR /model

COPY requirements.txt /model/
RUN python3 -m pip install --no-cache-dir -r /model/requirements.txt

COPY model.py /model/model.py
COPY aki_model/ /model/aki_model/

ENTRYPOINT ["python3", "/model/model.py"]
CMD ["--input=/data/test.csv", "--train=/data/training.csv", "--output=/data/aki.csv"]
