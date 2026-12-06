{
 "version": "2.0.0",
 "startPoint": {
  "x": 62.5,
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
    "x": 57.26,
    "y": 112.47
   },
   "controlPoints": [
    {
     "x": 60.25,
     "y": 129.76
    },
    {
     "x": 62.97,
     "y": 135.3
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
   "name": "2 S2_TO_GARDEN",
   "color": "#dc2626",
   "kind": "atomic",
   "locked": false,
   "endPoint": {
    "x": 11.28,
    "y": 11.01
   },
   "controlPoints": [
    {
     "x": -9.45,
     "y": 105.2
    },
    {
     "x": 48.5,
     "y": 23.46
    },
    {
     "x": 11.28,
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
   "name": "3 GARDEN_TO_S2",
   "color": "#dc2626",
   "kind": "atomic",
   "locked": false,
   "endPoint": {
    "x": 57.26,
    "y": 112.47
   },
   "controlPoints": [
    {
     "x": 45.55,
     "y": 43.62
    },
    {
     "x": 1.64,
     "y": 108.37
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
  "forwardVelocity": 60.8,
  "strafeVelocity": 51.8,
  "aVelocity": 3.141592653589793,
  "maxAcceleration": 60,
  "maxDeceleration": 60,
  "kFriction": 0.1,
  "safetyMargin": 1,
  "drivetrainOffsetX": 0,
  "drivetrainOffsetY": 0
 }
}