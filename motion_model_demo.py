
import random


class MotionModel:

    def __init__(self, std_dev=0.2, seed=42):

        self.std_dev = std_dev
        self.rng = random.Random(seed)

    def predict(self, previous_state, control):

        # Deterministic prediction
        return previous_state + control

    def sample(self, previous_state, control):

        predicted_state = self.predict(
            previous_state,
            control
        )

        # Sample process noise
        noise = self.rng.gauss(
            0.0,
            self.std_dev
        )

        # Generate one possible new state
        return predicted_state + noise


model = MotionModel(std_dev=0.2)

previous_state = 2.0
control = 1.0

prediction = model.predict(
    previous_state,
    control
)

print("Deterministic prediction:", prediction)

print("\nPossible robot positions:")

for i in range(10):

    position = model.sample(
        previous_state,
        control
    )

    print(f"Sample {i + 1}: {position:.4f} m")
