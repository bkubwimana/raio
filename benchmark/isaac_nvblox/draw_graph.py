"""Draw the Raio nodes and connections used in the Nvblox replay."""

import argparse
from pathlib import Path

import raio

from replay import make_raio_nodes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    raio.diagram(args.output, *make_raio_nodes())


if __name__ == "__main__":
    main()
