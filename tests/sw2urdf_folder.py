"""Synthetic SW2URDF feature folder shared by extraction tests."""


class _ConfigurationFolder:
    def __init__(self, children):
        self._children = children

    def GetFeatures(self):
        return self._children
