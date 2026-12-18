# Dimension-configurable GBP motion models

## Sources

- Patwardhan, Murai, and Davison, [Distributing Collaborative Multi-Robot Planning with Gaussian Belief Propagation](https://arxiv.org/html/2203.11618), sections III-B and IV.
- MAGICS, commit `8e0163776b3c317c283350e094c3c1e4be033e98`, especially `crates/magics/src/factorgraph/mod.rs`, `variable.rs`, `message.rs`, and `factor/interrobot.rs`.
- MAGICS paper, [A Multi-Agent Goal and Inter-agent Collision System](https://arxiv.org/html/2502.20369), section IV-A.

## Findings

1. The original planner uses a four-component planar state `(x, y, vx, vy)` at each future timestep with a constant-acceleration/noise-on-acceleration dynamics model. MAGICS retains that state shape. Extending the same position-plus-velocity pattern to one or three spatial dimensions is compatible with the formulation, but that generalization is architectural work rather than a result demonstrated by either paper.
2. Collision geometry is model-independent: the papers use planar positions, Euclidean separation, robot radii, and a hinge-style or soft inter-robot collision penalty. Static obstacles use a signed-distance field in the original paper. A soft penalty is a planning objective, not a geometric collision guarantee.
3. GBP messages are Gaussian information, represented by an information vector `eta` and precision matrix `Lambda`. MAGICS also stores the mean as a convenience. A variable-to-factor message excludes that factor's incoming contribution. Therefore, a full marginal and a cavity message are not generally interchangeable. Any cross-model protocol must preserve the factor-specific cavity semantics or explicitly define how a receiver reconstructs them.
4. The original paper creates symmetric inter-robot factor copies at paired timesteps. MAGICS supports a factor owned by one graph with an external-variable reference identified by graph and variable IDs. Symmetric duplicate ownership is consequently a design choice, not a GBP requirement.
5. The current repository is a different, valid modeling choice: it uses scalar route progress as the variable, derives a 3D position through planned edges, broadcasts scalar beliefs plus route metadata, and marginalizes an external scalar belief in a local inter-robot factor. The papers' 2D state is not directly represented by the current graph.

## Architectural implication

The generic layer should separate:

- state dimensionality and local Motion Model;
- factor definitions and model-specific dynamics;
- projection from model state to model-independent world-space position and uncertainty;
- the distributed message contract, including factor-specific cavity information;
- activation policy, which can be proximity-based with optional model-specific filters.

A 1D route model remains a concrete Motion Model. Holonomic 2D should be the first additional concrete model. Its state shape and world-space projection should make later 3D and non-holonomic models additive rather than requiring a rewrite of the solver's factor messaging.
