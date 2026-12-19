# MagSafe 3 in the Everyday MacBook task

The `mac-mag` task models the mechanical fit of the reversible, five-contact connector. It does not test charging. The field is an engineering estimate. **No instrumented MagSafe 3 pull curve or calibrated capture distance was available.**

## Evidence and assumptions

[Apple’s description](https://www.apple.com.cn/shop/product/mw633fe/a) supports guidance into the port and mechanical release under load. A [teardown](https://www.cnbeta.com.tw/articles/tech/1196137.htm) shows the five contacts and reversible face. A [2021 MacBook Pro review](https://www.userlandia.com/home/2021/10/the-2021-macbook-pro-review) describes easier vertical peeling than sideways release. The [14-inch drawing](https://developer.apple.com/download/files/accessories/dimensional-drawings/macbook-pro-14-inch.pdf#page=4) locates the port. Internal geometry, contact compliance and field range remain estimates.

A [14-inch owner](https://www.reddit.com/r/apple/comments/qp5kn8/psa_dont_rely_on_the_magsafe_connector_to/) reported supporting the laptop by the cable. A [16-inch M1 Max owner](https://www.reddit.com/r/macbookpro/comments/qh3tnv/magsafe_3_has_extremely_strong_magnets/) reported release around lift-off. Their [1.6 kg](https://support.apple.com/zh-cn/111902) and [2.2 kg](https://support.apple.com/zh-cn/111901) masses correspond to 15.69 and 21.57 N at standard gravity. These anecdotes do not control angle, acceleration or torque and provide no hard bounds. For a reproducible nominal scale we used the midpoint, 18.63 N. The two weights are sensitivity cases. Neither phone accessory ratings nor older MacBook generations set these parameters.

## Field and contact

The [field implementation](../engine/milli_living/magsafe.py) uses four samples in each body frame. With the insertion axis along +X, Y and Z are ±6.10 and ±0.82 mm. The face coordinates are −0.26 mm on the plug and 1.54 mm on the computer. With the pins at 1.226 mm the corresponding samples are 0.574 mm apart. This gives the nominal peak position of a regularized force law with length scale `a = 1.148 mm`.

For each of the two reversible correspondences, let `v_i` be the displacement from plug sample to port sample and `r` the RMS of the four vector lengths. Each force is `k v_i w(r) / (1 + r²/a²)^(5/2)`. The radial taper `w` is one through 4 mm RMS separation, then decreases smoothly to zero at 6 mm using a cubic smoothstep. These separations differ from the distance backed out from the seated position. The factor `k` normalizes the sum of axial forces at contact. Each correspondence derives from a radial potential of the RMS distance. The vector sum produces lateral guidance and the moments restore alignment. Both contributions are continuous through roll. Each pair acts along its connecting line and applies opposite loads at the two points.

Gravity, the 19 passive cord joints, the free computer and the five mechanical contact pairs remain active. The simulation does not move the plug by writing poses, welding bodies, enabling a latch or reading a success flag. The field never alters controls or observations. Near the connector, each 0.5 ms interval uses eight 62.5 µs integration steps with a 125 µs contact time constant on the pin faces. Each step runs collision checks. Geometry counters use the original 2 kHz time grid. The model hash covers the drawing, field revision and numeric parameters. The control-rate release test is unchanged.

## Reproduction

In an Everyday session the environment supplies the field. To integrate the current [portable example](../examples/everyday-mjcf/mac-mag/table.xml) separately, run the following from the repository root in a MILLI Python environment. Static XML viewers omit Python forces.

```python
from pathlib import Path

import mujoco as mj
import milli_sim

path = Path("examples/everyday-mjcf/mac-mag/table.xml").resolve()
with milli_sim.session():
    from milli_living.magsafe import MagSafe3

    model = mj.MjModel.from_xml_path(str(path))
    data = mj.MjData(model)
    magnet = MagSafe3(model)
    magnet.step(model, data, 600)
    mj.mj_forward(model, data)
```

Run `python -m unittest tools.test_magsafe` to check reversal, wrench balance, external loads, clock handling, capture and release. A fixture pulling at 10 mm/s through a 6 N/mm spring 32 mm behind the tip gave about 18.73 N axially, 5.99–6.00 N sideways at 60° and 2.05 N upward at 60°. These are simulation predictions. The desk can obstruct downward peeling. Clamping and the pull point must be reported with any comparison.

For a hardware fit, measure force against calibrated displacement on the same generation, at matching speeds on approach and withdrawal. Subtract fixture and cable bias, keep one outward-positive sign convention, separate contact hysteresis and hold out independent axial and angled runs. Estimate scale and range from the non-contact data. Validate release, flip symmetry, lateral guidance, capture from rest and peak contact loads independently of task scores. Do not interpret solver contact impulses as load-cell measurements.
