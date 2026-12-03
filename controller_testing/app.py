
import asyncio

from controller import WatchController


async def main():

    # Vytvoření tří nezávislých hodinek
    watch_1 = WatchController("watch_001")
    watch_2 = WatchController("watch_002")
    watch_3 = WatchController("watch_003")

    watches = [watch_1, watch_2, watch_3]

    # Spuštění všech hodinek
    for watch in watches:
        await watch.start()

    try:

        while True:

            await asyncio.sleep(1)
            for watch in watches:
                data_size = watch.data_size()
                if watch.running and data_size > 0:
                    data = await watch.read_data(data_size)
                    print(f"Device: {data[0].device_id}, Timestamp: {data[0].timestamp}, Value: {data[0].value}, Buffer Size: {data_size}")

    finally:

        # Zastavení všech hodinek
        for watch in watches:
            await watch.stop()


if __name__ == "__main__":
    asyncio.run(main())
