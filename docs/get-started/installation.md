---
title: Installation
description: Install TinyMPC
---

# Installing TinyMPC

Use the [Python interface](https://github.com/TinyMPC/tinympc-python) to [set up a problem](./examples.md#set-up-problem) or [generate C++ code](./examples.md#code-generation) for an embedded target. You can test the generated code in Python before deploying it. The [core solver](https://github.com/TinyMPC/TinyMPC) also builds directly from source.

For Crazyflie hardware, follow the [controller build and configuration guide](https://github.com/TinyMPC/tinympc-crazyflie).

Visit our [GitHub Discussions](https://github.com/orgs/TinyMPC/discussions) page for any questions related to the solver!

---

## Install from PyPI

!!!note "Currently only available on Linux operating systems"

``` bash
pip install --upgrade tinympc
```

Go to the [examples](./examples.md) page to see how to use TinyMPC.

<!-- To get started simply choose your language interface and follow the installation instructions (tested on Ubuntu 22.04): -->


<!-- 
=== "Python"

    Make sure you have an up-to-date version of pip, then

    ```bash
    pip install tinympc
    ```
    
    Go to the [examples](./examples.md) page to see how to use TinyMPC.

=== "Julia"

    !!! warning "The Julia interface is still under development. Do not expect correct behavior."

    Clone the GitHub repository with submodules

    `git clone --recurse-submodules https://github.com/TinyMPC/tinympc-julia.git`

    Run the `interactive_cartpole_ext.ipynb` example
    
=== "MATLAB"

    !!! warning "The MATLAB interface is still under development. Do not expect correct behavior."

    Clone the GitHub repository with submodules

    `git clone --recurse-submodules https://github.com/TinyMPC/tinympc-matlab.git`

    Run the `interactive_cartpole.mlx` example -->

---

## Build from source

If you'd like to build from source, you can do so by following these steps: 

Clone the repository and build the project

```bash
git clone https://github.com/TinyMPC/TinyMPC.git
cd TinyMPC
mkdir build
cd build
cmake ..
cmake --build .
```

Run an example from the build directory

```bash
./examples/quadrotor_hovering
```
