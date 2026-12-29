"""SwarmCycle simulator and control demo using the current training assets."""
from simulation.r1b_fit.run import Ride as BaseRide, main
from .mjcf import load_model
from .model import CONFIGS, HERE


class Ride(BaseRide):
    """Drive SwarmCycle with the same model and controller as the training environment."""
    profile = "swarmcycle"
    assets = HERE
    load = staticmethod(load_model)


if __name__ == "__main__":
    main(Ride, CONFIGS)
