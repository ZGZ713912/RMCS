import matplotlib.pyplot as plt
import numpy as np
import warp as wp


@wp.kernel
def height(mesh: wp.uint64, out: wp.array2d(dtype=float)):
    i, j = wp.tid()
    hit = wp.mesh_query_ray(
        mesh,
        wp.vec3(float(j) * 0.01 - 15.0, float(i) * 0.01 - 6.5, 0.0),
        wp.vec3(0.0, 0.0, -1.0),
        3.0,
    )
    out[i, j] = -hit.t if hit.result else -3.0


def mesh(name):
    a = np.load(name + ".npz")
    return wp.Mesh(
        wp.array(a["xyz"], dtype=wp.vec3, device="cuda"),
        wp.array(a["indices"], dtype=wp.int32, device="cuda"),
    )


if __name__ == "__main__":
    fig, axes = plt.subplots(2, 1, figsize=(13, 14))
    for ax, name in zip(axes, ["Collisions", "Visual"]):
        m = mesh(name)
        h = wp.zeros((1650, 3000), dtype=float, device="cuda")
        wp.launch(height, h.shape, inputs=[m.id, h], device="cuda")
        z = h.numpy()
        np.save(name, z)
        ax.imshow(z, origin="lower", extent=(-15, 15, -6.5, 10), vmin=-2.1, vmax=-1.1)
        ax.set_xticks(range(-14, 15))
        ax.set_yticks(range(-6, 10))
        ax.grid(alpha=0.2)
        ax.set_title(name)
    fig.tight_layout()
    fig.savefig("height.png", dpi=85)
