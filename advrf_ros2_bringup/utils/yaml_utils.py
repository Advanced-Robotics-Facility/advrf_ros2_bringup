"""Read YAML configuration and reject duplicate keys."""
from pathlib import Path

import yaml


class UniqueLoader(yaml.SafeLoader):
    """Reject accidental duplicate IDs/settings instead of silently keeping the last."""

    def construct_mapping(self, node, deep=False):
        self.flatten_mapping(node)
        result = {}

        for key_node, value_node in node.value:
            key = self.construct_object(key_node, deep=deep)

            if key in result:
                raise ValueError(f'Duplicate YAML key: {key}')

            result[key] = self.construct_object(value_node, deep=deep)

        return result


def read_yaml(path):
    with Path(path).open() as stream:
        value = yaml.load(stream, Loader=UniqueLoader)

    if not isinstance(value, dict):
        raise ValueError(f'{path}: expected a mapping')

    return value
