
import math


class BayesFilter:

    def __init__(self, initial_belief):

        self.belief = self.normalize(initial_belief)

    @staticmethod
    def normalize(probabilities):

        if any(
            not math.isfinite(p) or p < 0
            for p in probabilities
        ):
            raise ValueError("Invalid probabilities")

        total = sum(probabilities)

        if total <= 0:
            raise ValueError(
                "Cannot normalize zero probability"
            )

        return [
            p / total
            for p in probabilities
        ]

    def predict(self, transition_matrix):

        n = len(self.belief)

        predicted = [0.0] * n

        for new_state in range(n):

            for old_state in range(n):

                predicted[new_state] += (
                    transition_matrix[old_state][new_state]
                    * self.belief[old_state]
                )

        self.belief = self.normalize(predicted)

        return self.belief.copy()

    def correct(self, likelihoods):

        if len(likelihoods) != len(self.belief):
            raise ValueError("Invalid likelihood dimensions")

        corrected = [
            probability * likelihood
            for probability, likelihood
            in zip(self.belief, likelihoods)
        ]

        self.belief = self.normalize(corrected)

        return self.belief.copy()

    def get_belief(self):

        return self.belief.copy()

    def most_likely_state(self):

        return max(
            range(len(self.belief)),
            key=lambda i: self.belief[i]
        )
