{
 "version": "2.0.0",
 "startPoint": {
  "x": 56.0,
  "y": 9.0623,
  "headingDeg": 90,
  "locked": false
 },
 "lines": [
  {
   "id": "safe-0",
   "name": "1 UP_TO_BOTTOM (start -> S1)",
   "color": "#dc2626",
   "kind": "atomic",
   "locked": false,
   "endPoint": {
    "x": 56.8498,
    "y": 28.9887
   },
   "controlPoints": [
    {
     "x": 56.6,
     "y": 15.7
    },
    {
     "x": 56.7,
     "y": 22.3
    }
   ],
   "heading": {
    "type": "linear",
    "startDeg": 90,
    "endDeg": 90
   },
   "waitBeforeMs": 0,
   "waitBeforeName": "",
   "waitAfterMs": 450,
   "waitAfterName": "SHOOT"
  },
  {
   "id": "safe-1",
   "name": "2 PARK lane (S1 -> x 26.7)",
   "color": "#dc2626",
   "kind": "atomic",
   "locked": false,
   "endPoint": {
    "x": 26.7,
    "y": 28.9887
   },
   "controlPoints": [],
   "heading": {
    "type": "linear",
    "startDeg": 90,
    "endDeg": 180
   },
   "waitBeforeMs": 0,
   "waitBeforeName": "",
   "waitAfterMs": 0,
   "waitAfterName": ""
  },
  {
   "id": "safe-2",
   "name": "3 PARK (lane -> loading zone)",
   "color": "#dc2626",
   "kind": "atomic",
   "locked": false,
   "endPoint": {
    "x": 10.5668,
    "y": 115.9821
   },
   "controlPoints": [],
   "heading": {
    "type": "linear",
    "startDeg": 180,
    "endDeg": 180
   },
   "waitBeforeMs": 0,
   "waitBeforeName": "",
   "waitAfterMs": 0,
   "waitAfterName": ""
  }
 ],
 "shapes": [],
 "sequence": [
  {
   "kind": "path",
   "lineId": "safe-0"
  },
  {
   "kind": "path",
   "lineId": "safe-1"
  },
  {
   "kind": "path",
   "lineId": "safe-2"
  }
 ],
 "fieldPoints": [],
 "robot": {
  "rLength": 18,
  "rWidth": 18,
  "forwardVelocity": 57.7,
  "strafeVelocity": 42.9,
  "aVelocity": 3.141592653589793,
  "maxAcceleration": 60,
  "maxDeceleration": 60,
  "kFriction": 0.1,
  "safetyMargin": 1,
  "drivetrainOffsetX": 0,
  "drivetrainOffsetY": 0
 }
}