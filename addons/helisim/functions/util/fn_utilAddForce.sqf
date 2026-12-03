//Force at the center of mass, its moment as a torque - impulse and point in model space
params ["_heli", "_impulse", "_point"];

private _com = getCenterOfMass _heli;
_heli addForce [_heli vectorModelToWorld _impulse, _com];
//addTorque is world space and left-handed
_heli addTorque (_heli vectorModelToWorld (((_point vectorDiff _com) vectorCrossProduct _impulse) vectorMultiply -1));
