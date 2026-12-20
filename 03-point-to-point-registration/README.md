# Introduction
In the previous chapter, we discussed correspondence search and different strategies for finding corresponding points between two point clouds. Once a set of correspondences is available, the next step is to estimate the rigid transformation that best aligns these corresponding points.

In this chapter, we focus on point-to-point registration, where the objective is to find the optimal rotation and translation that minimize the distances between corresponding points, assuming the point to point corresondences are known. We first introduce the mathematical formulation of the registration problem and then discuss how to estimate the optimal rigid transformation using Singular Value Decomposition (SVD). Finally, we discuss some limitations and challenges of point-to-point registration.


# Point-to-Point Registration

Point-to-point registration is a method for estimating the rigid transformation between two point clouds by minimizing the Euclidean distances between corresponding points.

Consider two point clouds, $P_i$ (target) and $P_j$ (source), with a set of $N$ known correspondences:

$$
\mathcal{C} = \{(\mathbf{p}_i^k, \mathbf{p}_j^k)\}_{k=1}^{N}
$$

where $\mathbf{p}_i^k \in P_i$ and $\mathbf{p}_j^k \in P_j$ represent a pair of corresponding points.

As discussed in Chapter 01, a rigid transformation consists of a rotation matrix $R \in SO(3)$ and a translation vector $\mathbf{t} \in \mathbb{R}^3$. Applying this transformation to a source point gives

$$
\hat{\mathbf{p}}_i^k = R\mathbf{p}_j^k + \mathbf{t}
$$

where $\hat{\mathbf{p}}_i^k$ is the transformed source point expressed in the target coordinate frame.

Ideally, the transformed source point should coincide with its corresponding target point:

$$
\mathbf{p}_i^k = R\mathbf{p}_j^k + \mathbf{t}
$$

However, due to measurement noise and other uncertainties, exact alignment is generally not possible. Therefore, we define a residual vector for each correspondence as

$$
\mathbf{e}_k = \mathbf{p}_i^k - (R\mathbf{p}_j^k + \mathbf{t})
$$

The objective is to find the rotation and translation that best align the source point cloud with the target point cloud by minimizing the sum of squared Euclidean distances between corresponding points:

$$
(R^{\ast}, \mathbf{t}^{\ast}) =
\underset{R \in SO(3),\, \mathbf{t} \in \mathbb{R}^3}{\arg\min}
\sum_{k=1}^{N}
\left\|
\mathbf{p}_i^k - (R\mathbf{p}_j^k + \mathbf{t})
\right\|_2^2
$$

where

- $R^*$ is the optimal rotation matrix,
- $\mathbf{t}^*$ is the optimal translation vector,
- $N$ is the number of known correspondences,
- $\|\cdot\|_2^2$ represents the squared Euclidean distance.

This formulation is known as the **point-to-point least-squares registration problem**.

When the <ins>correspondences are known and fixed (which is not the case in reality)</ins>, the optimal rigid transformation can be computed in closed form using Singular Value Decomposition (SVD), without requiring iterative nonlinear optimization.

In the following sections, we will derive this solution step by step, starting with **Centroid Alignment**.
