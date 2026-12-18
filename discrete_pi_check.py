"""Small motor-free board checks; run automatically before driver creation."""
from discrete_pi import DiscretePI

class _Cell:
    def __init__(self, value):
        self.value = value

def run_checks():
    c = DiscretePI(_Cell(2.0), -9.0, 9.0, _Cell(0.5))
    # (label, I[k], error, expected limited voltage, expected I[k+1])
    cases = (
        ("unsaturated", 1.0, 1.0, 2.5, 2.0),
        ("upper hold", 0.0, 6.0, 9.0, 0.0),
        ("lower hold", 0.0, -6.0, -9.0, 0.0),
        ("upper unwind", 30.0, -1.0, 9.0, 29.0),
        ("lower unwind", -30.0, 1.0, -9.0, -29.0),
        ("boundary integrate", 2.0, 4.0, 9.0, 6.0),
    )
    for name, initial, error, voltage, next_sum in cases:
        c.integral = initial
        result = c.update(error, 0.0, 0.01)
        if abs(result-voltage) > 1e-5 or abs(c.integral-next_sum) > 1e-5:
            raise AssertionError("PI check failed: " + name)
        print("PI check:", name, "u =", result, "I_next =", c.integral)
    c.reset()
    assert c.integral == 0.0
    other = DiscretePI(_Cell(2.0), -9.0, 9.0, _Cell(0.5))
    assert c.update(1.0, 0.0, 0.01) == other.update(1.0, 0.0, 0.02)
    assert c.integral == other.integral == 1.0  # no dt in sum
    c.reset()
    assert other.integral == 1.0  # independent wheel states
    print("PI numeric checks = PASS")
    return True

if __name__ == "__main__":
    run_checks()
