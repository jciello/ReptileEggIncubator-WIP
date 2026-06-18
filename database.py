from loguru import logger
import sys

logger.remove()
logger.add(sys.stdout, format="{time} {temperature}", temperature="INFO", enqueue=True)
def logging(log:any):
    logger.info(log)
    sys.stdout.flush()