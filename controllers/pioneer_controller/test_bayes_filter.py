
import matplotlib.pyplot as plt
import numpy as np

from bayes_filter import BayesFilter
from sensor_model import SensorModel


cells = ["A", "B", "C", "D", "E"]

positions = [0, 1, 2, 3, 4]

initial_belief = [
    0.1, 0.6, 0.2, 0.1, 0.0
]

transition_matrix = [
    [0.1, 0.8, 0.1, 0.0, 0.0],
    [0.0, 0.1, 0.8, 0.1, 0.0],
    [0.0, 0.0, 0.1, 0.8, 0.1],
    [0.0, 0.0, 0.0, 0.1, 0.9],
    [0.0, 0.0, 0.0, 0.0, 1.0]
]


bayes = BayesFilter(initial_belief)

sensor = SensorModel(std_dev=0.5)


# STEP 1: Motion prediction
predicted_belief = bayes.predict(
    transition_matrix
)


# STEP 2: Sensor measurement
wall_x = 5.0

observed_distance = 3.0

likelihoods = []

for position in positions:

    expected = sensor.expected_measurement(
        position,
        wall_x
    )

    likelihood = sensor.likelihood(
        observed_distance,
        expected
    )

    likelihoods.append(likelihood)


# STEP 3: Measurement correction
corrected_belief = bayes.correct(
    likelihoods
)


# STEP 4: Display results
print("Initial belief:")
print(np.round(initial_belief, 4))

print("\nPredicted belief:")
print(np.round(predicted_belief, 4))

print("\nCorrected belief:")
print(np.round(corrected_belief, 4))

best_state = bayes.most_likely_state()

print(
    f"\nMost likely cell: "
    f"{cells[best_state]}"
)

print(
    f"Confidence: "
    f"{corrected_belief[best_state] * 100:.2f}%"
)

print(
    f"Total probability: "
    f"{sum(corrected_belief):.4f}"
)


# STEP 5: Visualize belief
x = np.arange(len(cells))

width = 0.25

plt.figure(figsize=(10, 5))

plt.bar(
    x - width,
    initial_belief,
    width,
    label="Initial belief"
)

plt.bar(
    x,
    predicted_belief,
    width,
    label="Predicted belief"
)

plt.bar(
    x + width,
    corrected_belief,
    width,
    label="Corrected belief"
)

plt.xticks(x, cells)

plt.xlabel("Robot position")
plt.ylabel("Probability")
plt.title("Discrete Bayes Filter - Localization")

plt.ylim(0, 1)

plt.legend()
plt.grid(axis="y", alpha=0.3)
plt.tight_layout()
plt.show()
