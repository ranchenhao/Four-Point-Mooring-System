"""
Centralized colored logger for the supply platform project.
Provides debug, info, success, warning, error, fatal levels with ANSI colors.
"""

import sys
import logging
import datetime
import os

logging.SUCCESS = 25
logging.FATAL = 60
logging.addLevelName(logging.SUCCESS, "SUCCESS")
logging.addLevelName(logging.FATAL, "FATAL")

_LEVEL_COLORS = {
    logging.DEBUG: "\033[36m",
    logging.INFO: "\033[37m",
    logging.SUCCESS: "\033[32m",
    logging.WARNING: "\033[33m",
    logging.ERROR: "\033[31m",
    logging.FATAL: "\033[35m",
}

_LEVEL_NAMES = {
    logging.DEBUG: "DEBUG",
    logging.INFO: "INFO",
    logging.SUCCESS: "SUCCESS",
    logging.WARNING: "WARN",
    logging.ERROR: "ERROR",
    logging.FATAL: "FATAL",
}

_RESET = "\033[0m"
_BOLD = "\033[1m"


class _ColoredFormatter(logging.Formatter):
    def format(self, record):
        color = _LEVEL_COLORS.get(record.levelno, _RESET)
        name = _LEVEL_NAMES.get(record.levelno, record.levelname)
        ts = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
        module = record.name or "root"
        msg = record.getMessage()
        return f"{color}{_BOLD}[{name}]{_RESET} {ts} {module} | {msg}"


class _SupplyPlatformLogger(logging.Logger):
    def success(self, msg, *args, **kwargs):
        if self.isEnabledFor(logging.SUCCESS):
            self._log(logging.SUCCESS, msg, args, **kwargs)

    def fatal(self, msg, *args, **kwargs):
        if self.isEnabledFor(logging.FATAL):
            self._log(logging.FATAL, msg, args, **kwargs)


logging.setLoggerClass(_SupplyPlatformLogger)

_handler = logging.StreamHandler(sys.stderr)
_handler.setFormatter(_ColoredFormatter())
_handler.setLevel(logging.DEBUG)

_root = logging.getLogger("supply_platform")
_root.addHandler(_handler)
_root.setLevel(logging.INFO)


def get_logger(name: str) -> logging.Logger:
    short = name.replace("supply_platform.", "")
    return logging.getLogger(f"supply_platform.{short}")


def set_level(level: int):
    _root.setLevel(level)


def set_debug():
    set_level(logging.DEBUG)


def set_info():
    set_level(logging.INFO)


def set_warning():
    set_level(logging.WARNING)


def set_error():
    set_level(logging.ERROR)


_LEVEL_ENV_MAP = {
    "DEBUG": logging.DEBUG,
    "INFO": logging.INFO,
    "SUCCESS": logging.SUCCESS,
    "WARNING": logging.WARNING,
    "WARN": logging.WARNING,
    "ERROR": logging.ERROR,
    "FATAL": logging.FATAL,
}

def _init_from_env():
    import os
    level_str = os.environ.get("LOG_LEVEL", "").upper()
    if not level_str:
        return
    if level_str.isdigit():
        level = int(level_str)
    else:
        level = _LEVEL_ENV_MAP.get(level_str)
    if level is not None:
        set_level(level)


def _init_file_handler():
    """Initialize file handler for logging to data/*.txt"""
    project_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    data_dir = os.path.join(project_root, 'data')
    os.makedirs(data_dir, exist_ok=True)

    timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    log_filename = f"{timestamp}_logger.txt"
    log_filepath = os.path.join(data_dir, log_filename)

    file_handler = logging.FileHandler(log_filepath, encoding='utf-8')
    file_handler.setLevel(logging.DEBUG)
    file_formatter = logging.Formatter(
        '[%(levelname)s] %(asctime)s %(name)s | %(message)s',
        datefmt='%Y-%m-%d %H:%M:%S'
    )
    file_handler.setFormatter(file_formatter)

    _root.addHandler(file_handler)


_init_from_env()
_init_file_handler()
