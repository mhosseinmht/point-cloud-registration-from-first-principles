# Introduction

In the previous chapter, we introduced rigid transformations and their role in point cloud registration. One common approach to registering two point clouds is to identify corresponding points between them and then estimate the rigid transformation that best aligns these correspondences.

In this chapter, we focus on the correspondence search problem. We first introduce the concept of point correspondences and then discuss different strategies for finding them, including nearest-neighbor search and efficient search methods such as KD-trees. Finally, we discuss some common challenges in correspondence search and strategies for rejecting incorrect correspondences.


# Correspondence Search

In point cloud registration, a correspondence refers to a pair of points from two different point clouds that represent the same physical location or surface in the environment.

Consider two point clouds, $P_i$ and $P_j$, where $P_i$ is the target point cloud and $P_j$ is the source point cloud. The objective of correspondence search is to identify pairs of points $(\mathbf{p}_i, \mathbf{p}_j)$ that correspond to the same physical location.

We can represent a set of correspondences as

$$
\mathcal{C} = \{(\mathbf{p}_i^k, \mathbf{p}_j^k)\}_{k=1}^{N}
$$

where

- $\mathcal{C}$ is the set of correspondences,
- $\mathbf{p}_i^k \in P_i$ is a point in the target point cloud,
- $\mathbf{p}_j^k \in P_j$ is its corresponding point in the source point cloud,
- $N$ is the number of correspondences.

In practice, finding correct correspondences is challenging because point clouds may be captured from different viewpoints, contain measurement noise, have different point densities, or only partially overlap.

One common approach to finding correspondences is to search for the closest point in the target point cloud for each point in the source point cloud. This approach is known as **Nearest Neighbor Search**, which we will discuss in the next section.


# Nearest Neighbor Search

Nearest Neighbor (NN) search is one of the most common approaches to finding correspondences between two point clouds. The main idea is simple: for each point in the source point cloud, we find the closest point in the target point cloud based on a distance metric.

Consider two point clouds, $P_i$ (target) and $P_j$ (source). For each source point $\mathbf{p}_j^k \in P_j$, we search for the target point $\mathbf{p}_i^* \in P_i$ that minimizes the Euclidean distance between them:

$$
\mathbf{p}_i^* = \underset{\mathbf{p}_i \in P_i}{\arg\min} \left\| \mathbf{p}_i - \mathbf{p}_j^k \right\|_2
$$

where

- $\mathbf{p}_j^k$ is the query point from the source point cloud,
- $\mathbf{p}_i^*$ is the nearest point in the target point cloud,
- $\|\cdot\|_2$ represents the Euclidean distance.

In point cloud registration, the two point clouds may initially be expressed in different coordinate frames. Therefore, the source points are typically transformed into the target coordinate frame using the current estimate of the rigid transformation before searching for correspondences.

The nearest-neighbor search can then be expressed as

$$
\mathbf{p}_i^* = \underset{\mathbf{p}_i \in P_i}{\arg\min} \left\| \mathbf{p}_i - (R\mathbf{p}_j^k + \mathbf{t}) \right\|_2
$$

where $R$ and $\mathbf{t}$ represent the current estimates of rotation and translation.

The resulting point pairs are considered candidate correspondences for the registration process.

However, the nearest point is not necessarily the correct corresponding point. Measurement noise, different point densities, partial overlap, and large initial misalignment can lead to incorrect correspondences.

In the next section, we will discuss how nearest-neighbor search can be implemented efficiently using different search strategies.
