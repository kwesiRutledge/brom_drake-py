# Cornell Tech workcell

Simple models of the robot workcell used by the `CornellTech1` production.
They are built from boxes and cylinders. The main dimensions were measured with a tape
measure in the real workcell; the rest are estimated from a photo.

- `robot_cart.sdf`: a mobile cart made of aluminum extrusions (1.54 m x 0.645 m, top
  surface 0.34 m above the floor), with an emergency stop in line with the arm and a
  cardboard box at the front-left. The frame `cart_body` is at the center of the cart's
  top surface; +x points along the cart's length and +y toward the back.
- `office_desk.sdf`: the desk behind the cart, with two monitors and a pedestal. The frame
  `desk_body` is on the floor, below the center of the desktop; +y points away from the cart.

Both models only have one (static) link each and should be welded to the world.

## Measurements

In the world frame of `CornellTech1`: the origin is the center of the arm's base on the
cart's top, +x runs along the cart toward the arm, +y points toward the desk, and +z up.

| Measured | Value |
| --- | --- |
| Cart top (length x width), height above the floor | 1.54 m x 0.645 m, 0.34 m |
| Arm base to the cart's right (+x) end, back (+y) edge, front edge | 0.2825 m, 0.18 m, 0.465 m |
| E-stop button top above the cart top | 0.10 m |
| Cardboard box (x, y, z) | 0.3225 m x 0.21 m x 0.08 m |
| Desktop (x, y), height above the cart top | 1.205 m x 1.22 m, 0.39 m |
| Arm base to the desktop's front edge (+y) | 0.14 m |
| Pedestal (x, y, z) | 0.385 m x 0.5725 m x 0.63 m |
| Monitor screen tops above the desktop | 0.505 m |
| Monitor centers (-x, +y from the arm base) | 0.81 m and 0.49 m; 0.61 m |

Not measured (estimated): the e-stop's and cardboard box's positions, how far the desk's
right end extends past the arm (0.15 m), the pedestal's position, the monitors' screen
size, and the beaker's position. The desktop's height above the floor measured 0.71 m,
2 cm less than the floor-to-cart and cart-to-desktop measurements give; the model uses
the latter, which matter for collisions with the arm.
