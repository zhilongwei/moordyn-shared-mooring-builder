# MoorDyn Topology Helpers

Small Python utilities for building MoorDyn point and line sections for floating
offshore wind mooring layouts. The current examples cover two, three, and six
semi-sub floaters (e.g., [IEA-15-240-RWT-UMaineSemi](https://github.com/IEAWindSystems/IEA-15-240-RWT)) with anchor lines and shared mooring lines.

## Setup

Use Python 3.10 or newer, then install the project dependencies:

```bash
pip install matplotlib
```

The examples use only the standard library plus Matplotlib for plotting.

## Run Examples

Print the default three-floater example:

```bash
python shared_mooring_example.py
```

Run a specific case:

```bash
python shared_mooring_example.py two
python shared_mooring_example.py three
python shared_mooring_example.py six
```

Run all cases:

```bash
python shared_mooring_example.py all
```

Show the topology plot:

```bash
python shared_mooring_example.py three --show
```

## Example Figure

The figure below shows the generated topology for the three-floater example.

![Three-floater MoorDyn topology example](docs/topology_example.png)

Write the generated `POINTS` and `LINES` sections to text files:

```bash
python shared_mooring_example.py all --write
```

The output files are named like `two_fowts_sections.txt`,
`three_fowts_sections.txt`, and `six_fowts_sections.txt`.

## Notes

- Vessel points are printed in floater-local coordinates for MoorDyn.
- Free and fixed points are printed in global coordinates.
- Anchor lines attach to one floater.
- Shared lines connect fairleads on two different floaters.

## License

This project is licensed under the MIT License. See `LICENSE` for details.
