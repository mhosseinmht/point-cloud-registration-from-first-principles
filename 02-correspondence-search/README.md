# Introduction

In the previous chapter, we introduced rigid transformations and their role in point cloud registration. One common approach to registering two point clouds is to identify corresponding points between them and then estimate the rigid transformation that best aligns these correspondences.

In this chapter, we focus on the correspondence search problem. We first introduce the concept of point correspondences and then discuss different strategies for finding them, including nearest-neighbor search and efficient search methods such as KD-trees. Finally, we discuss some common challenges in correspondence search and strategies for rejecting incorrect correspondences.


# Correspondence Search

In point cloud registration, a correspondence refers to a pair of points from two different point clouds that represent the same physical location or surface in the environment.

Consider two point clouds, $P_i$ and $P_j$, where $P_i$ is the target point cloud and $P_j$ is the source point cloud. Figure 1 shows two point sets before the correspondences are explicitly indicated.

<p align="center">
  <img src="figures/correpondences_search_1.png" width="500">
</p>

<p align="center">
  <em>Figure 1: Two point sets observed at different instances. The blue and red points represent the target and source point sets, respectively.</em>
</p>

The objective of correspondence search is to identify pairs of points $(\mathbf{p}_i, \mathbf{p}_j)$ that correspond to the same physical location.

We can represent a set of correspondences as

$$
\mathcal{C} = \{(\mathbf{p}_i^k, \mathbf{p}_j^k)\}_{k=1}^{N}
$$

where

- $\mathcal{C}$ is the set of correspondences,
- $\mathbf{p}_i^k \in P_i$ is a point in the target point cloud,
- $\mathbf{p}_j^k \in P_j$ is its corresponding point in the source point cloud,
- $N$ is the number of correspondences.

Figure 2 illustrates an example of known correspondences between two point sets.

<p align="center">
  <img src="figures/correpondences_search_2.png" width="500">
</p>

<p align="center">
  <em>Figure 2: Example of known correspondences between two point sets. Each dashed line connects a point in the source set to its corresponding point in the target set.</em>
</p>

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


# Efficient Nearest Neighbor Search

In the previous section, we introduced nearest-neighbor search as a method for finding correspondences between two point clouds. However, searching for the closest point can become computationally expensive when dealing with large point clouds.

In this section, we discuss two approaches to implementing nearest-neighbor search: **Brute-Force Search** and **KD-Tree Search**.

## Brute-Force Search

The simplest way to find the nearest neighbor of a query point is to calculate its Euclidean distance to every point in the target point cloud and select the point with the smallest distance.

Consider a source point $\mathbf{p}_j^k$ and a target point cloud $P_i$ containing $M$ points. Brute-force search computes the distance between the query point and all $M$ target points:

$$
d_m = \left\| \mathbf{p}_i^m - \mathbf{p}_j^k \right\|_2
$$

The nearest neighbor is then selected as

$$
m^* = \underset{m \in \{1,\ldots,M\}}{\arg\min} d_m
$$

If the source point cloud contains $N$ points, finding one nearest neighbor for every source point requires $O(NM)$ distance evaluations.

Although brute-force search is straightforward and guarantees an exact nearest neighbor, its computational cost becomes significant for large point clouds.

## KD-Tree Search

A KD-tree (K-Dimensional Tree) is a spatial data structure that organizes points in a $K$-dimensional space to accelerate nearest-neighbor search. For 3D point clouds, $K=3$.

Instead of comparing each query point with every target point, a KD-tree recursively partitions the space into smaller regions using axis-aligned splitting planes.

The construction of a KD-tree generally follows these steps:

1. Select one coordinate axis (e.g., X, Y, or Z).
2. Choose a splitting value, often the median coordinate along the selected axis.
3. Divide the points into two subsets based on the splitting value.
4. Recursively repeat the process for each subset until a stopping criterion is reached.

Once the KD-tree is constructed, nearest-neighbor search traverses the tree to find the region containing the query point. It then examines candidate points and explores other regions only when they could contain a closer point.

For a balanced KD-tree, nearest-neighbor search typically requires approximately $O(\log M)$ time per query in favorable conditions, although the worst-case complexity remains $O(M)$.

Building a balanced KD-tree generally requires $O(M \log M)$ time.

Therefore, for $N$ query points, the total expected computational cost can be approximated as

$$
O(M \log M + N \log M)
$$

under favorable search conditions.

KD-trees are widely used in point cloud registration algorithms, particularly ICP, because they can significantly reduce the computational cost of finding nearest-neighbor correspondences.

## Brute-Force vs. KD-Tree Search

| Property | Brute-Force Search | KD-Tree Search |
|---|---|---|
| Search strategy | Compare against all target points | Use hierarchical spatial partitioning |
| Preprocessing | Not required | Tree construction |
| Search complexity per query | $O(M)$ | Typically $O(\log M)$ in favorable conditions |
| Worst-case search complexity | $O(M)$ | $O(M)$ |
| Additional memory | Minimal | Required for tree structure |
| Exact nearest neighbor | Yes | Yes, with exact search |
| Suitable for large point clouds | Computationally expensive | Generally more efficient |

Although KD-trees can significantly accelerate nearest-neighbor search, their performance depends on factors such as the number of points, dimensionality, and spatial distribution.

In the next section, we will discuss how to reject incorrect correspondences that may arise even when the nearest neighbor is found accurately.


# Correspondence Rejection

In the previous sections, we discussed how nearest-neighbor search can be used to find correspondences between two point clouds and how spatial data structures such as KD-trees can accelerate this process.

However, the nearest point in the target point cloud is not necessarily the correct corresponding point. Incorrect correspondences may occur due to measurement noise, partial overlap, different point densities, or large initial misalignment between the point clouds.

To reduce the influence of incorrect correspondences on the registration process, different correspondence rejection strategies can be applied.

## Maximum Correspondence Distance

One of the simplest correspondence rejection strategies is to define a maximum distance threshold. If the Euclidean distance between two corresponding points exceeds this threshold, the correspondence is rejected.

Consider a candidate correspondence $(\mathbf{p}_i^k, \mathbf{p}_j^k)$. Its Euclidean distance after applying the current rigid transformation is

$$
d_k = \left\| \mathbf{p}_i^k - (R\mathbf{p}_j^k + \mathbf{t}) \right\|_2
$$

The correspondence is accepted if

$$
d_k \leq d_{\max}
$$

where $d_{\max}$ is the maximum allowed correspondence distance.

A smaller threshold can reject more incorrect correspondences, but it may also reject valid correspondences when the initial alignment is poor. On the other hand, a larger threshold allows more correspondences but increases the risk of accepting incorrect matches.

## Mutual Nearest Neighbor

Another strategy is Mutual Nearest Neighbor (MNN) matching. In this approach, a correspondence is accepted only if the two points are each other's nearest neighbors.

For example, consider a source point $\mathbf{p}_j^k$ and its nearest neighbor $\mathbf{p}_i^m$ in the target point cloud.

The correspondence is accepted only if:

1. $\mathbf{p}_i^m$ is the nearest neighbor of $\mathbf{p}_j^k$ in the target point cloud.
2. $\mathbf{p}_j^k$ is also the nearest neighbor of $\mathbf{p}_i^m$ in the source point cloud.

This approach helps reject ambiguous correspondences where multiple source points are matched to the same target point.

However, mutual nearest-neighbor matching does not guarantee that all accepted correspondences are correct.

## Surface Normal Compatibility

If surface normals are available, they can provide additional geometric information for evaluating correspondences.

Two points representing the same local surface are generally expected to have compatible surface normal directions after applying the current rotation estimate.

Consider the surface normals $\mathbf{n}_i^k$ and $\mathbf{n}_j^k$ associated with a candidate correspondence. Their compatibility can be evaluated using

$$
\mathbf{n}_i^k \cdot (R\mathbf{n}_j^k) \geq \cos(\theta_{\max})
$$

where $\theta_{\max}$ is the maximum allowed angle between the transformed source normal and the target normal.

This condition assumes unit-length normals with consistently oriented directions.

Correspondences with significantly different normal directions can be rejected because they may belong to different surfaces.

However, this approach requires reliable surface normal estimates, which may be affected by noise and local surface geometry.


## Robust Kernels

Another approach to reducing the influence of incorrect correspondences is to use robust kernels during the registration optimization process. Unlike correspondence rejection methods, which remove correspondences based on predefined criteria, robust kernels reduce the contribution of correspondences with large residual errors to the optimization objective.

Common robust kernels include Huber, Cauchy, and Geman-McClure. We will discuss their mathematical formulations and applications in more detail in Chapter 06, **Robust Registration**.


# Limitations and Challenges

Although nearest-neighbor search and correspondence rejection strategies can help identify reliable correspondences, finding correct correspondences between two point clouds remains challenging in practice.

Some common challenges include:

- **Large Initial Misalignment:** When two point clouds have a significant difference in their initial positions or orientations, nearest-neighbor search may associate points that do not represent the same physical surface. This can lead to incorrect correspondences and poor registration results.

- **Partial Overlap:** Two point clouds captured from different viewpoints may only share a portion of the environment. Points belonging to non-overlapping regions do not have valid correspondences in the other point cloud, but nearest-neighbor search may still assign them to unrelated points.

- **Measurement Noise:** Sensor measurements contain noise that affects the estimated positions of 3D points. As a result, points representing the same physical surface may not have identical coordinates, making correspondence search less reliable.

- **Different Point Densities:** Point clouds captured from different distances, viewing angles, or sensors may have different sampling densities. This can make it difficult to identify corresponding points accurately.

- **Repetitive or Symmetric Geometry:** Environments containing repetitive structures, such as warehouse racks, corridors, or similar-looking objects, may produce ambiguous correspondences. Different regions of the environment can have similar geometric characteristics, increasing the possibility of incorrect matches.

- **Computational Complexity:** Large point clouds may contain hundreds of thousands or millions of points. Although spatial data structures such as KD-trees can accelerate nearest-neighbor search, finding correspondences can still represent a significant portion of the total registration time.

These challenges demonstrate that efficient nearest-neighbor search alone does not guarantee reliable point cloud registration. The quality of the estimated correspondences directly affects the accuracy and robustness of the transformation estimation process.

In the next chapter, we will assume that a set of point correspondences is already available and focus on estimating the rigid transformation that best aligns them using **Point-to-Point Registration**.
