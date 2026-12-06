import rospkg
import os
import functools
from concurrent.futures import ThreadPoolExecutor 
import asyncio
from aiohttp import web 
import json 
import traceback
import time
import logging

logger = logging.getLogger(__name__)


class ThrottledLog:
    """Log a recurring error with its traceback the first time, then at most once per
    period with the number of repeats; log when the failing operation succeeds again."""

    def __init__(self, logger, what, period=10.0):
        self.logger = logger
        self.what = what
        self.period = period
        self.count = 0
        self.last = 0.0

    def error(self, e):
        self.count += 1
        now = time.monotonic()
        if self.count == 1:
            self.logger.error(f'{self.what} failed: {type(e).__name__}: {e}', exc_info=e)
            self.last = now
        elif now - self.last > self.period:
            self.logger.error(f'{self.what} still failing ({self.count} times): {type(e).__name__}: {e}')
            self.last = now

    def ok(self):
        if self.count > 0:
            self.logger.warning(f'{self.what} working again (after {self.count} failures)')
        self.count = 0


class ThrottledErrors:
    """For errors raised by many independent calls (e.g. ros callbacks), where a success
    says nothing about the others: one ThrottledLog per distinct error."""

    def __init__(self, logger, what, period=10.0, max_keys=100):
        self.logger = logger
        self.what = what
        self.period = period
        self.max_keys = max_keys
        self.logs = {}

    def error(self, e):
        tb = e.__traceback__
        while tb is not None and tb.tb_next is not None:
            tb = tb.tb_next
        where = f' at {tb.tb_frame.f_code.co_filename}:{tb.tb_lineno}' if tb is not None else ''
        key = f'{type(e).__name__}{where}'
        log = self.logs.get(key)
        if log is None:
            if len(self.logs) >= self.max_keys:
                self.logs.clear()
            log = self.logs[key] = ThrottledLog(self.logger, self.what, self.period)
        log.error(e)

th_executor = ThreadPoolExecutor(max_workers=8)

rospack = rospkg.RosPack()


def str2bool(string):
    valid = string.lower() in ('true', 'false', 'yes', 'no', '1', '0')
    if not valid:
        raise ValueError(f'string "{string}" can not be converted to bool')
    return string.lower() in ('true', 'yes', '1')


def resolve_ros_uri(uri: str):
    
    if uri.startswith('package://'):
        tokens = uri[10:].split('/')
        pkg = tokens[0]
        pkg_path = rospack.get_path(pkg)
        return os.path.join(pkg_path, *tokens[1:])
    else:
        return uri


async def to_thread(func, *args, **kwargs):
    loop = asyncio.get_running_loop()
    func = functools.partial(func, *args, **kwargs)
    fut = loop.run_in_executor(th_executor, func)
    await asyncio.wait([fut])
    if fut.exception():
        raise fut.exception()
    return fut.result()


def handle_exceptions(func):

    @functools.wraps(func)
    async def async_wrapper(self, *args, **kwargs):
        try:
            return await func(self, *args, **kwargs)
        except asyncio.CancelledError:
            raise
        except Exception as e:
            logger.exception(f'{func.__qualname__} failed: {type(e).__name__}: {e}')
            return web.Response(text=json.dumps({
                    'success': False, 
                    'message': f'{e.__class__.__name__} {e}',
                    }))

    return async_wrapper


def print_exceptions(func):

    @functools.wraps(func)
    async def async_wrapper(self, *args, **kwargs):
        try:
            return await func(self, *args, **kwargs)
        except asyncio.CancelledError:
            raise
        except Exception as e:
            logger.exception(f'{func.__qualname__} failed: {type(e).__name__}: {e}')
    return async_wrapper


def sync_loop(func, dt, on_exception=print):

    # @functools.wraps(func)
    async def async_wrapper(*args, **kwargs):
        t0 = time.time()
        while True:
            try:
                await func(*args, **kwargs)
            except asyncio.CancelledError:
                raise
            except Exception as e:
                logger.exception(f'{func.__qualname__} failed: {type(e).__name__}: {e}')
                await on_exception(f'{func.__name__} failed with exception: {e.__class__.__name__} {e}')         
            finally:
                t0 += dt
                await asyncio.sleep(t0 - time.time())

    return async_wrapper
