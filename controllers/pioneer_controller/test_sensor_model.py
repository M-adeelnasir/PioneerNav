
from sensor_model import SensorModel


sensor = SensorModel(std_dev=0.2)

wall_x = 5.0
observed = 1.52

possible_positions = [3.0, 3.5, 4.0]

likelihoods = []

for position in possible_positions:

    expected = sensor.expected_measurement(
        position,
        wall_x
    )

    likelihood = sensor.likelihood(
        observed,
        expected
    )

    likelihoods.append(likelihood)

    print(
        f"Position: {position:.2f} m | "
        f"Expected: {expected:.2f} m | "
        f"Likelihood: {likelihood:.4f}"
    )


# Normalize assuming equal prior probabilities
total = sum(likelihoods)

print("\nUpdated probabilities:")

for position, likelihood in zip(
    possible_positions,
    likelihoods
):

    probability = likelihood / total

    print(
        f"Position {position:.2f} m: "
        f"{probability * 100:.2f}%"
    )
