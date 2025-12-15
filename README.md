# horizon_sim

`horizon_sim` is a Python-based simulation framework for modeling and visualizing the dynamics of multiple interacting bodies under Newtonian gravity. It is designed for educational and research purposes, providing tools for simulating, animating, and analyzing n-body problems in three dimensions.

## Features

- **N-body simulation** using Newtonian physics
- **Customizable integrators**: Runge-Kutta 4 (RK4), Euler, and SciPy's ODE solvers
- **3D trajectory visualization** with Matplotlib
- **Modular design** for easy extension and integration

## Requirements

- Python 3.8+
- numpy
- scipy
- matplotlib

## Installation

Change directory to the project root and install the package:

```bash
pip install -e .
```

## Usage

1. **Define bodies** with mass, position, and velocity.
2. **Create a `WorldState`** with the initial configuration.
3. **Select a physics model** (e.g., Newtonian gravity).
4. **Simulate** the system and **visualize** the results.

Example (see `horizon.py`):

```python
from horizon_sim.physics import Newton, WorldState
# Define your bodies and initial state
# Run simulation and visualize
```

To run the example, you need to install the dependencies. The dependencies are automatically installed when you install the package.

## Project Structure

- `src/horizon_sim/physics.py`: Core physics models and integrators
- `src/horizon_sim/body.py`, `components.py`: Data structures for bodies and components

## License

MIT License

## Acknowledgments

Built with Python, NumPy, SciPy, and Matplotlib.