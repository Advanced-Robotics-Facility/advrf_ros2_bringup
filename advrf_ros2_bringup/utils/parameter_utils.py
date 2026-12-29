"""Helpers for ROS parameter files and dotted parameter names."""

from .yaml_utils import read_yaml


def flatten(document, prefix=''):
    result = {}

    for key, value in document.items():
        name = f'{prefix}.{key}' if prefix else str(key)

        if isinstance(value, dict):
            result.update(flatten(value, name))
        else:
            result[name] = value

    return result


def unflatten(parameters):
    result = {}

    for name, value in parameters.items():
        target = result
        keys = name.split('.')

        for key in keys[:-1]:
            target = target.setdefault(key, {})

        target[keys[-1]] = value

    return result


def node_parameters_from_document(document, node, namespace):
    result = {}
    full = '/' + '/'.join(filter(None, [namespace.strip('/'), node]))

    for key in ('/**', f'/**/{node}', node, full):
        result.update(document.get(key, {}).get('ros__parameters', {}))

    return result


def node_parameters(path, node, namespace=''):
    return node_parameters_from_document(read_yaml(path), node, namespace)
