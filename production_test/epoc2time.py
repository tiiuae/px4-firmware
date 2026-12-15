#!/usr/bin/env python3
"""Convert Unix epoch seconds to/from YYYYMMDD-HHMMSS, always in UTC."""

import argparse
from datetime import datetime, timedelta, timezone
import re


EPOCH = datetime(1970, 1, 1, tzinfo=timezone.utc)


def convert(value):
    """Detect the input format and return its UTC conversion; reject invalid input."""
    if re.fullmatch(r"[0-9]{8}-[0-9]{6}", value):
        date = datetime.strptime(value, "%Y%m%d-%H%M%S").replace(tzinfo=timezone.utc)
        return str((date - EPOCH) // timedelta(seconds=1))
    if re.fullmatch(r"-?[0-9]+", value):
        date = EPOCH + timedelta(seconds=int(value))
        return f"{date.year:04d}{date:%m%d-%H%M%S}"
    raise ValueError("expected integer epoch seconds or YYYYMMDD-HHMMSS (UTC, 24-hour time)")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("value", help="epoch seconds or YYYYMMDD-HHMMSS; both use UTC")
    args = parser.parse_args()
    try:
        print(convert(args.value))
    except (ValueError, OverflowError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
