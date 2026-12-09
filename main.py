import asyncio
from queue import Queue as ThreadQueue
from fastapi import FastAPI, WebSocket
import uvicorn

import config
from modules.imu_receiver import imu_receiver_loop
from modules.imu_processor import IMUProcessor
from modules.vision_processor import VisionProcessor
from modules.state_machine import StateMachine
from modules.fusion import Fusion

app = FastAPI()

# 전역 상태
calib_data = config.load_calibration("calibration/stereo_world.yaml")
vision_queue = ThreadQueue(maxsize=100)
vision_processor = VisionProcessor(calib_data, vision_queue)


@app.on_event("startup")
async def startup():
    vision_processor.start()
    print("[STARTUP] Vision started")


@app.on_event("shutdown")
async def shutdown():
    vision_processor.stop()


@app.websocket("/stream")
async def stream(websocket: WebSocket):
    await websocket.accept()
    print("[WS] Client connected")
    
    imu_queue = asyncio.Queue(maxsize=200)
    imu_processor = IMUProcessor(sample_rate_hz=100.0)
    state_machine = StateMachine()
    fusion = Fusion(imu_processor, state_machine, imu_queue, vision_queue)
    
    # IMU 수신 태스크 시작
    imu_task = asyncio.create_task(
        imu_receiver_loop(imu_queue, config.UDP_HOST, config.UDP_PORT)
    )
    
    try:
        await fusion.run(websocket)
    finally:
        imu_task.cancel()
        print("[WS] Client disconnected")


if __name__ == "__main__":
    uvicorn.run(app, host=config.WS_HOST, port=config.WS_PORT)