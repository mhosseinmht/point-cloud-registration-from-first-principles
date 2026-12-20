# Introduction
In the previous chapter, we discussed correspondence search and different strategies for finding corresponding points between two point clouds. Once a set of correspondences is available, the next step is to estimate the rigid transformation that best aligns these corresponding points.

In this chapter, we focus on point-to-point registration, where the objective is to find the optimal rotation and translation that minimize the distances between corresponding points, assuming that the point-to-point correspondences are known and fixed. We first introduce the mathematical formulation of the registration problem and then discuss how to estimate the optimal rigid transformation using Singular Value Decomposition (SVD). Finally, we discuss some limitations and challenges of point-to-point registration.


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


# Centroid Alignment

The first step in solving the point-to-point registration problem is to compute the centroids of the corresponding points in the source and target point clouds.

The centroids are calculated as

$$
\bar{\mathbf{p}}_i = \frac{1}{N}\sum_{k=1}^{N}\mathbf{p}_i^k
$$

$$
\bar{\mathbf{p}}_j = \frac{1}{N}\sum_{k=1}^{N}\mathbf{p}_j^k
$$

where $\bar{\mathbf{p}}_i$ and $\bar{\mathbf{p}}_j$ are the centroids of the corresponding points in the target and source point clouds, respectively.

Next, we subtract the centroids from their corresponding points:

$$
\mathbf{q}_i^k = \mathbf{p}_i^k - \bar{\mathbf{p}}_i
$$

$$
\mathbf{q}_j^k = \mathbf{p}_j^k - \bar{\mathbf{p}}_j
$$

This operation is called **centering**. It moves the centroids of both sets of corresponding points to the origin while preserving their relative geometry.

Figure 1 illustrates the corresponding point sets before and after centering.

<p align="center">
  <img src="figures/before_centering.png" width="350">
  <img src="figures/after_centering.png" width="350">
</p>

<p align="center">
  <em>Figure 1: Centroid alignment of two corresponding point sets. Left: Before centering, the target (blue) and source (red) point sets have different centroid positions and orientations. Right: After centering, both centroids coincide at the origin, while the relative rotation between the point sets remains unchanged.</em>
</p>

By centering the points, we can separate rotation estimation from translation estimation. Therefore, the original optimization problem can be reduced to finding the optimal rotation between the centered points:

$$
R^{\ast} =
\underset{R \in SO(3)}{\arg\min}
\sum_{k=1}^{N}
\left\|
\mathbf{q}_i^k - R\mathbf{q}_j^k
\right\|_2^2
$$

Once the optimal rotation is estimated, the translation can be recovered using the centroids.

In the next section, we will discuss how to estimate the optimal rotation using **Singular Value Decomposition (SVD)**.


# Optimal Rotation Estimation

After centering the corresponding points, the next step is to estimate the optimal rotation matrix that minimizes the distances between them.

This can be solved using **Singular Value Decomposition (SVD)**.

First, we construct the cross-covariance matrix from the centered source and target points:

$$
H = \sum_{k=1}^{N} \mathbf{q}_j^k (\mathbf{q}_i^k)^T
$$

where $H \in \mathbb{R}^{3 \times 3}$ represents the relationship between the centered corresponding points.

Next, we apply SVD to decompose the cross-covariance matrix:

$$
H = U\Sigma V^T
$$

where

- $U$ and $V$ are orthogonal matrices,
- $\Sigma$ is a diagonal matrix containing the singular values.

Using the resulting matrices, the optimal rotation is computed as

$$
R^{\ast} = VDU^T
$$

where

```math
D =
\begin{bmatrix}
1 & 0 & 0 \\
0 & 1 & 0 \\
0 & 0 & \det(VU^T)
\end{bmatrix}
```

The correction matrix $D$ ensures that the resulting rotation matrix has a determinant of $+1$, preventing reflections and guaranteeing a valid rotation matrix.

Therefore, the optimal rotation matrix $R^{\ast}$ minimizes the sum of squared Euclidean distances between the centered corresponding points.

In the next section, we will use the estimated rotation to recover the **Optimal Translation**.


# Optimal Translation Estimation

After estimating the optimal rotation matrix $R^{\ast}$ using SVD, the next step is to calculate the optimal translation vector.

Recall that the centroids of the corresponding target and source points are $\bar{\mathbf{p}}_i$ and $\bar{\mathbf{p}}_j$, respectively.

Since the rigid transformation should align the centroid of the source points with the centroid of the target points, we have

$$
\bar{\mathbf{p}}_i = R^{\ast}\bar{\mathbf{p}}_j + \mathbf{t}^{\ast}
$$

Rearranging this equation gives the optimal translation:

$$
\mathbf{t}^{\ast} = \bar{\mathbf{p}}_i - R^{\ast}\bar{\mathbf{p}}_j
$$

Therefore, once the optimal rotation is estimated, the translation can be calculated directly from the centroids.

Finally, the complete rigid transformation is constructed as

```math
T^{\ast} =
\begin{bmatrix}
R^{\ast} & \mathbf{t}^{\ast} \\
\mathbf{0}^T & 1
\end{bmatrix}
```

where $T^{\ast} \in SE(3)$ represents the estimated rigid transformation that best aligns the source point cloud with the target point cloud under the point-to-point least-squares objective.

In the next section, we will summarize the complete point-to-point registration procedure.
