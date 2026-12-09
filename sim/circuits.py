# Load board electrical parameters for the ngspice simulations.
import board_params


def design():
    return board_params


_PREFIX = {"p": 1e-12, "n": 1e-9, "u": 1e-6, "m": 1e-3, "k": 1e3, "M": 1e6, "R": 1.0}


#parse a schematic value string to a number in base SI units
def value(s):
    s = s.strip().rstrip("HF")
    i = 0
    while i < len(s) and (s[i].isdigit() or s[i] == "."):
        i += 1
    num, rest = s[:i], s[i:]
    if not rest:
        return float(num)
    mult = _PREFIX[rest[0]]
    tail = rest[1:]
    return (float(num) + float(tail) / 10 ** len(tail)) * mult if tail else float(num) * mult


#the value string of a component by reference
def val(ref, d=None):
    d = d or design()
    return d.COMPONENTS[ref][2]
