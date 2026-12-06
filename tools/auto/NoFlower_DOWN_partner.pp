{
 "version": "2.0.0",
 "startPoint": {
  "x": 33.0,
  "y": 135.0,
  "headingDeg": 270,
  "locked": false
 },
 "lines": [
  {
   "id": "nf-0",
   "name": "1 DOWN_TO_S2",
   "color": "#dc2626",
   "kind": "atomic",
   "locked": false,
   "endPoint": {
    "x": 58.5,
    "y": 111.47
   },
   "controlPoints": [
    {
     "x": 28.71,
     "y": 124.6
    },
    {
     "x": 54.23,
     "y": 114.05
    }
   ],
   "heading": {
    "type": "linear",
    "startDeg": 270,
    "endDeg": 270
   },
   "waitBeforeMs": 0,
   "waitBeforeName": "",
   "waitAfterMs": 2600,
   "waitAfterName": "WAIT FOR PARTNER TIP + SHOOT"
  },
  {
   "id": "nf-1",
   "name": "2 S2_TO_GARDEN_IN",
   "color": "#dc2626",
   "kind": "atomic",
   "locked": false,
   "endPoint": {
    "x": 14.5,
    "y": 11.01
   },
   "controlPoints": [
    {
     "x": -5.69,
     "y": 112.31
    },
    {
     "x": 49.48,
     "y": 27.06
    },
    {
     "x": 14.5,
     "y": 17.02
    }
   ],
   "heading": {
    "type": "linear",
    "startDeg": 270,
    "endDeg": 270
   },
   "waitBeforeMs": 0,
   "waitBeforeName": "",
   "waitAfterMs": 3920,
   "waitAfterName": "INTAKE + SWEEP"
  },
  {
   "id": "nf-2",
   "name": "3 GARDEN_IN_TO_S2",
   "color": "#dc2626",
   "kind": "atomic",
   "locked": false,
   "endPoint": {
    "x": 58.5,
    "y": 111.47
   },
   "controlPoints": [
    {
     "x": 41.83,
     "y": 43.5
    },
    {
     "x": 1.97,
     "y": 110.83
    }
   ],
   "heading": {
    "type": "linear",
    "startDeg": 270,
    "endDeg": 270
   },
   "waitBeforeMs": 0,
   "waitBeforeName": "",
   "waitAfterMs": 400,
   "waitAfterName": "SHOOT"
  },
  {
   "id": "nf-3",
   "name": "4 S2_TO_PARK",
   "color": "#dc2626",
   "kind": "atomic",
   "locked": false,
   "endPoint": {
    "x": 10.57,
    "y": 115.98
   },
   "controlPoints": [
    {
     "x": 34.01,
     "y": 112.61
    },
    {
     "x": 48.82,
     "y": 123.18
    }
   ],
   "heading": {
    "type": "linear",
    "startDeg": 270,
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
   "lineId": "nf-0"
  },
  {
   "kind": "path",
   "lineId": "nf-1"
  },
  {
   "kind": "path",
   "lineId": "nf-2"
  },
  {
   "kind": "path",
   "lineId": "nf-3"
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