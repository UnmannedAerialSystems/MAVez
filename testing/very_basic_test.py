import asyncio
import time
import logging

from MAVez.controller import Controller
from MAVez.coordinate import Coordinate
from MAVez.enums.mav_message import MAVMessage
from MAVez.safe_logger import configure_logging

async def main():
    logger = configure_logging(level=logging.DEBUG)
    async with Controller(timesync=True, logger=logger) as controller:
        print("\nController started.")

        # Allow clock synchronization to initialize
        await asyncio.sleep(5)

        print("\nMonitoring connection...")
        print("Stop SITL while this test is running.\n")

        for i in range(30):
            if not controller._Controller__running.is_set():
                print("Connection lost. Ending test.")
                break

            print("Attitude age:", controller.get_message_age(MAVMessage.ATTITUDE))
            await asyncio.sleep(1)

asyncio.run(main())