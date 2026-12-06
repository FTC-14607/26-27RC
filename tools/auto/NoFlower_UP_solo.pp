{
 "version": "2.0.0",
 "startPoint": {
  "x": 57.0,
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
    "x": 58.5,
    "y": 29.99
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
   "name": "2 STRAFE_TURN_1",
   "color": "#dc2626",
   "kind": "atomic",
   "locked": false,
   "endPoint": {
    "x": 40.9,
    "y": 28.99
   },
   "controlPoints": [
    {
     "x": 52.63,
     "y": 29.66
    },
    {
     "x": 46.77,
     "y": 29.32
    }
   ],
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
   "id": "nf-2",
   "name": "3 STRAFE_TURN_2",
   "color": "#dc2626",
   "kind": "atomic",
   "locked": false,
   "endPoint": {
    "x": 24.95,
    "y": 28.99
   },
   "controlPoints": [
    {
     "x": 35.58,
     "y": 28.99
    },
    {
     "x": 30.27,
     "y": 28.99
    }
   ],
   "heading": {
    "type": "linear",
    "startDeg": 180,
    "endDeg": 270
   },
   "waitBeforeMs": 0,
   "waitBeforeName": "",
   "waitAfterMs": 0,
   "waitAfterName": ""
  },
  {
   "id": "nf-3",
   "name": "4 STRAFE_3",
   "color": "#dc2626",
   "kind": "atomic",
   "locked": false,
   "endPoint": {
    "x": 22.0,
    "y": 28.99
   },
   "controlPoints": [
    {
     "x": 23.97,
     "y": 28.99
    },
    {
     "x": 22.98,
     "y": 28.99
    }
   ],
   "heading": {
    "type": "linear",
    "startDeg": 270,
    "endDeg": 270
   },
   "waitBeforeMs": 0,
   "waitBeforeName": "",
   "waitAfterMs": 300,
   "waitAfterName": "ALIGN"
  },
  {
   "id": "nf-4",
   "name": "5 ABOVE_TO_GARDEN",
   "color": "#dc2626",
   "kind": "atomic",
   "locked": false,
   "endPoint": {
    "x": 14.5,
    "y": 11.01
   },
   "controlPoints": [
    {
     "x": 19.5,
     "y": 23.0
    },
    {
     "x": 17.0,
     "y": 17.01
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
   "id": "nf-5",
   "name": "6 GARDEN_IN_TO_S2",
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
   "id": "nf-6",
   "name": "7 S2_TO_PARK",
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
  },
  {
   "kind": "path",
   "lineId": "nf-5"
  },
  {
   "kind": "path",
   "lineId": "nf-6"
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