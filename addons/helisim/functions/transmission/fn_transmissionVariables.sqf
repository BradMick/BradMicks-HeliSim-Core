params ["_heli", "_config"];

_heli setVariable ["bmkhs_xmsnOutputRpm", 0.0];
_heli setVariable ["bmkhs_xmsnDeltaRpm",  0.0];
_heli setVariable ["bmkhs_xmsnDiagLast",  0];
//Drivetrain drag - constant torque, as a fraction of each engine's 100% torque. 0 when not declared
_heli setVariable ["bmkhs_drivetrainDrag", getNumber (_config >> "drivetrainDrag")];
//And what it loses of the torque going through, a share. 0 when not declared
_heli setVariable ["bmkhs_drivetrainLoss", getNumber (_config >> "drivetrainLoss")];
