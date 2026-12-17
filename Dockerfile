FROM python:3.13-slim
RUN apt-get update && apt-get install -y --no-install-recommends libgl1 libegl1 libgomp1 libx11-6 libusb-1.0-0 libudev1 libidn2-0 libunistring5 libbsd0 libmd0 libcap2 libxcb1 libxau6 libxdmcp6 && rm -rf /var/lib/apt/lists/*
WORKDIR /app
COPY requirements.txt .
RUN pip install --no-cache-dir -r requirements.txt
COPY . .
RUN mkdir -p /app/jobs && chmod -R 777 /app/jobs
ENV HANGARSCAN_JOBS=/app/jobs PYTHONUNBUFFERED=1
EXPOSE 7860
CMD ["uvicorn", "web.app:app", "--host", "0.0.0.0", "--port", "7860"]
