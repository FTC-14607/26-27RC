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
   "id": "nf-0",
   "name": "1 UP_TO_S1",
   "color": "#dc2626",
   "kind": "atomic",
   "locked": false,
   "endPoint": {
    "x": 56.85,
    "y": 28.99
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
   "waitAfterMs": 400,
   "waitAfterName": "SHOOT"
  },
  {
   "id": "nf-1",
   "name": "2 S1_TO_S2",
   "color": "#dc2626",
   "kind": "atomic",
   "locked": false,
   "endPoint": {
    "x": 57.26,
    "y": 112.47
   },
   "controlPoints": [
    {
     "x": 13.08,
     "y": 30.48
    },
    {
     "x": 15.71,
     "y": 100.17
    },
    {
     "x": 36.42,
     "y": 110.77
    }
   ],
   "heading": {
    "type": "linear",
    "startDeg": 90,
    "endDeg": 270
   },
   "waitBeforeMs": 0,
   "waitBeforeName": "",
   "waitAfterMs": 400,
   "waitAfterName": "SHOOT LEFTOVER"
  },
  {
   "id": "nf-2",
   "name": "3 S2_TO_GARDEN",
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
   "id": "nf-3",
   "name": "4 GARDEN_TO_S2",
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
   "waitAfterMs": 1400,
   "waitAfterName": "SHOOT x2"
  },
  {
   "id": "nf-4",
   "name": "5 S2_TO_PARK",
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
  },
  {
   "kind": "path",
   "lineId": "nf-4"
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