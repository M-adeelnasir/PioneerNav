
import numpy as np
import matplotlib.pyplot as plt


# Use a reproducible random number generator
rng = np.random.default_rng(42)

# Gaussian distribution parameters
mean = 0.0
std_dev = 0.1

num_samples = 10000

# Generate Gaussian noise
noise = rng.normal(
    loc=mean,
    scale=std_dev,
    size=num_samples
)

# Calculate statistics from generated samples
sample_mean = np.mean(noise)
sample_variance = np.var(noise)
sample_std_dev = np.std(noise)

print("===== GAUSSIAN NOISE =====")

print(f"Number of samples: {num_samples}")
print(f"Expected mean: {mean}")
print(f"Sample mean: {sample_mean:.5f}")

print(f"Expected variance: {std_dev ** 2:.5f}")
print(f"Sample variance: {sample_variance:.5f}")

print(f"Expected std: {std_dev}")
print(f"Sample std: {sample_std_dev:.5f}")


# Visualize noise distribution
plt.figure(figsize=(10, 5))

plt.hist(
    noise,
    bins=50,
    density=True,
    alpha=0.7,
    label="Generated noise"
)

# Calculate theoretical Gaussian density
x = np.linspace(
    mean - 4 * std_dev,
    mean + 4 * std_dev,
    500
)

pdf = (
    1 / (std_dev * np.sqrt(2 * np.pi))
) * np.exp(
    -0.5 * ((x - mean) / std_dev) ** 2
)

plt.plot(
    x,
    pdf,
    linewidth=2,
    label="Theoretical Gaussian"
)

plt.axvline(
    mean,
    linestyle="--",
    label="Mean"
)

plt.xlabel("Noise (meters)")
plt.ylabel("Probability Density")
plt.title("Gaussian Noise Experiment")

plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()
