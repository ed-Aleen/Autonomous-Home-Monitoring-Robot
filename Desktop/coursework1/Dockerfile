# FROM ubuntu:oracular
# RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get -yq install python3-pip python3-venv
# COPY requirements.txt /model/
# RUN python3 -m venv /model
# RUN /model/bin/pip3 install -r /model/requirements.txt
# COPY model.py /model/
# ENTRYPOINT ["/model/bin/python3", "/model/model.py"]
# CMD ["--input=/data/test.csv", "--output=/data/aki.csv"]
FROM python:3.12.3-slim

# (Optional but often needed by scikit-learn runtime)
RUN apt-get update && apt-get install -y --no-install-recommends libgomp1 \
  && rm -rf /var/lib/apt/lists/*

WORKDIR /model
COPY requirements.txt /model/
RUN python3 -m pip install --no-cache-dir -r /model/requirements.txt

COPY model.py /model/
ENTRYPOINT ["python3", "/model/model.py"]
CMD ["--input=/data/test.csv", "--output=/data/aki.csv"]
