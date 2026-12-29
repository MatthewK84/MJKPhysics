"""Reads what `mjk export` writes: one topic after another, each a table of columns over time."""

import json
from collections import defaultdict
from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import cast

import numpy as np
from mcap.reader import make_reader
from numpy.typing import NDArray

type Values = NDArray[np.float64]

type Message = Mapping[str, float | bool]


@dataclass(frozen=True)
class Topic:
    """The messages of one topic: a value for each time, NaN where a message lacks it."""

    columns: Mapping[str, Values]
    descriptions: Mapping[str, str]

    def __getitem__(self, name: str) -> Values:
        """The column called `name`, such as `down_m`."""
        return self.columns[name]

    @property
    def time_s(self) -> Values:
        """When each message was, from the start of the run."""
        return self.columns["time_s"]

    def between(self, start_s: float, end_s: float) -> "Topic":
        """The messages from `start_s` to `end_s`."""
        inside = (self.time_s >= start_s) & (self.time_s <= end_s)
        columns = {name: values[inside] for name, values in self.columns.items()}
        return Topic(columns, self.descriptions)

    def at(self, times_s: Values, name: str) -> Values:
        """The column called `name` at other times, on straight lines between the messages."""
        return np.interp(times_s, self.time_s, self[name])


def column(messages: Iterable[Message], name: str) -> Values:
    """The property called `name` of each message."""
    return np.array([message.get(name, np.nan) for message in messages], dtype=np.float64)


def described(schema: bytes) -> dict[str, str]:
    """The description of each property in a topic's JSON Schema."""
    properties = cast("dict[str, dict[str, str]]", json.loads(schema)["properties"])
    return {name: own.get("description", "") for name, own in properties.items()}


def read(path: Path) -> dict[str, Topic]:
    """The topics of numbers in the MCAP file at `path`; its events are not among them.

    Raises `mcap.exceptions.McapError` if the file is damaged.
    """
    messages: defaultdict[str, list[Message]] = defaultdict(list)
    descriptions: dict[str, dict[str, str]] = {}
    with path.open("rb") as file:
        for schema, channel, message in make_reader(file, validate_crcs=True).iter_messages():
            if schema is None or channel.topic == "/events":
                continue
            if channel.topic not in descriptions:
                descriptions[channel.topic] = described(schema.data)
            messages[channel.topic].append(json.loads(message.data))
    return {
        topic: Topic(
            {name: column(own, name) for name in descriptions[topic]}, descriptions[topic]
        )
        for topic, own in messages.items()
    }
