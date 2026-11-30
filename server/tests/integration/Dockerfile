ARG CONCERT_TEST_IMAGE
FROM ${CONCERT_TEST_IMAGE}

RUN apt-get update && apt-get install -y --no-install-recommends gcc libc6-dev \
    && pip install --no-cache-dir aiohttp asyncudp 'protobuf>=5.29.0,<5.29.9' rospkg netifaces 'setuptools<81' \
    && rm -rf /var/lib/apt/lists/*
COPY server/src /gui/src
COPY server/tests/integration /gui/tests
WORKDIR /gui
ENV PYTHONPATH=/gui/src:/gui/src/xbot2_gui_server/proto:/workspace
CMD ["pytest", "--timeout=90", "-v", "/gui/tests/test_launcher_live.py"]
