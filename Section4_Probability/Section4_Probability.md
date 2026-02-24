 # Probability Theory for Robot Localization – Review Notes

> **Course Source**: This content is based on Section 4 of the Udemy course  
> **"Self-Driving and ROS 2: Learn by Doing - Map & Localization"**  
> [Link to Course](https://www.udemy.com/course/self-driving-and-ros-2-learn-by-doing-map-localization/)

## Table of Contents
1. [Why Probability Theory in Robotics?](#1-why-probability-theory-in-robotics)
2. [Events, Sets, and Robot Localization](#2-events-sets-and-robot-localization)
3. [Total Probability Theorem](#3-total-probability-theorem)
4. [Bayes' Theorem](#4-bayes-theorem)
5. [Interpretation of Bayes' Theorem Terms](#5-interpretation-of-bayes-theorem-terms)
6. [Example: Robot Localization](#6-example-robot-localization)
7. [Sensor Noise in the Real World](#7-sensor-noise-in-the-real-world)
8. [Importance in Robotics](#8-importance-in-robotics)
9. [Key Takeaway](#9-key-takeaway)

---

## 1. Why Probability Theory in Robotics?

In real-world robotics, unlike ideal simulated environments, sensor measurements are affected by **uncertainty and noise**.

Because of this, probability theory becomes a fundamental tool to:

- **Model uncertainty** - Quantify the unknown aspects of the robot's state
- **Combine sensor information** - Fuse data from multiple noisy sensors
- **Estimate the robot's position** - Solve the localization problem
- **Build robust algorithms** - Create systems that work reliably in noisy environments

---

## 2. Events, Sets, and Robot Localization

Consider a robot moving inside a park.

- **B**: the set of all possible positions of the robot in the park
- **A**: a subset of B, representing the positions where the robot is on a specific path

So:
```
A ⊂ B
```

Now assume the park is divided into three regions based on detectable landmarks:

- **B₁**: playground area
- **B₂**: lake area
- **B₃**: trees area

These subsets form a **partition** of the space B.

---

## 3. Total Probability Theorem

The set A (robot on the path) can be expressed as:

```
A = (A ∩ B₁) ∪ (A ∩ B₂) ∪ (A ∩ B₃)
```

From probability theory, this leads to:

```
P(A) = P(A ∩ B₁) + P(A ∩ B₂) + P(A ∩ B₃)
```

Using conditional probability:

```
P(A ∩ Bᵢ) = P(A | Bᵢ) · P(Bᵢ)
```

So the **Total Probability Theorem** becomes:

```
P(A) = ∑ P(A | Bᵢ) · P(Bᵢ)  for i = 1 to n
```

### Meaning

The probability of an event **A** can be computed by conditioning on another event **B**, especially when:

- Direct computation of P(A) is difficult
- Conditional probabilities are easier to estimate

---

## 4. Bayes' Theorem

Bayes' theorem provides a systematic way to **update probabilities when new information is observed**.

From conditional probability:

```
P(A ∩ B) = P(A | B) · P(B)
```
```
P(A ∩ B) = P(B | A) · P(A)
```

Since intersections are symmetric:

```
P(A | B) · P(B) = P(B | A) · P(A)
```

Rearranging:

```
P(A | B) = [P(B | A) · P(A)] / P(B)
```

This is **Bayes' Theorem**.

---

## 5. Interpretation of Bayes' Theorem Terms

| Term | Symbol | Meaning | Localization Analogy |
|------|--------|---------|---------------------|
| **Posterior** | P(A | B) | Updated probability after observing new evidence | Robot's new belief about its position after sensor reading |
| **Prior** | P(A) | Initial belief before observing new data | Robot's initial guess of its position |
| **Likelihood** | P(B | A) | Probability of observing the evidence assuming A is true | How likely is this sensor reading if robot is at position A? |
| **Marginal Probability** | P(B) | Overall probability of observing the evidence | Normalization factor ensuring probabilities sum to 1 |

---

## 6. Example: Robot Localization

Let's see how Bayes' theorem applies to robot localization:

- **Initial uncertainty**: robot position known within **5 meters** (Prior)
- **Sensors detect no landmarks** → high uncertainty remains
- **Robot moves and detects a landmark** (e.g., a tree) → new evidence (Likelihood)
- **Uncertainty reduces** to **2 meters** (Posterior)

Bayes' theorem mathematically describes how this **belief update** happens when new sensor data becomes available.

---

## 7. Sensor Noise in the Real World

Real sensors do **not** produce clean signals.

### Sensor Noise

Noise is an **undesired random fluctuation** added to sensor measurements that degrades signal quality.

### Causes of Noise

- **Intrinsic sensor properties** (e.g., temperature effects)
- **Electrical interference** from nearby components
- **Signal transmission** through cables
- **External environmental factors** (weather, lighting, obstacles)

As a result, sensor outputs are:

- Noisy
- Uncertain
- Sometimes incorrect

---

## 8. Importance in Robotics

Because robot localization relies heavily on sensor data:

| Challenge | Solution Using Probability |
|-----------|---------------------------|
| Noisy measurements | Model noise as probability distributions |
| Uncertainty in position | Represent belief as probability density |
| Multiple sensors | Fuse data using probabilistic methods |
| Dynamic environments | Update beliefs recursively |

Probability theory is essential for:

- **Recursive localization** - Updating position estimates over time
- **Probabilistic filters** (Kalman filters, Particle filters)
- **Sensor fusion** - Combining camera, LiDAR, and IMU data
- **Robust decision making** - Acting despite uncertainty

---

## 9. Key Takeaway

Probability theory allows robots to:

- **Reason under uncertainty** - Make decisions with incomplete information
- **Fuse noisy sensor data** - Combine multiple imperfect measurements
- **Continuously improve localization estimates** - Update beliefs as new data arrives

It forms the foundation of modern robotics, machine learning, and autonomous systems.

> **"Uncertainty is not a bug to be eliminated, but a feature to be modeled."**

---

## Summary Table: Key Concepts

| Concept | Formula | Application in Robotics |
|---------|---------|------------------------|
| **Total Probability** | P(A) = ∑ P(A|Bᵢ)·P(Bᵢ) | Computing overall position probability |
| **Conditional Probability** | P(A|B) = P(A∩B)/P(B) | Probability of position given sensor reading |
| **Bayes' Theorem** | P(A|B) = [P(B|A)·P(A)]/P(B) | Updating position belief with new data |
| **Prior** | P(A) | Initial position estimate |
| **Likelihood** | P(B|A) | Sensor model probability |
| **Posterior** | P(A|B) | Updated position estimate |

---

## References

- **Main Course**: "Self-Driving and ROS 2: Learn by Doing - Map & Localization" (Udemy, Section 4)
- [Probability Theory Basics](https://www.probabilitycourse.com/)
- [Bayes' Theorem Explained](https://betterexplained.com/articles/an-intuitive-and-short-explanation-of-bayes-theorem/)
- [Sensor Noise in Robotics](https://www.sciencedirect.com/topics/engineering/sensor-noise)
- [Probabilistic Robotics by Thrun, Burgard, Fox](https://www.probabilistic-robotics.org/)

---

##  Notes

- All theoretical content is based on **Section 4** of the Udemy course
- Concepts are connected directly to robot localization applications
- Mathematical formulas are clearly presented with their practical interpretations
- This section provides the mathematical foundation for the localization algorithms in Section 5
```

 