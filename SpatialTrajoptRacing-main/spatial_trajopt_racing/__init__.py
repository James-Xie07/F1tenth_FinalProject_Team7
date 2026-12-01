"""Package exports loaded lazily so map-processing tools need no GUI backend."""
__all__ = ['RacelineGUI', 'RacelineOptim', 'gen_centerline_from_img']


def __getattr__(name):
    if name == 'RacelineGUI':
        from .gui import RacelineGUI
        return RacelineGUI
    if name == 'RacelineOptim':
        from .optimizer import RacelineOptim
        return RacelineOptim
    if name == 'gen_centerline_from_img':
        from .utils import gen_centerline_from_img
        return gen_centerline_from_img
    raise AttributeError(name)
