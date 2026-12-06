{
 "version": "2.0.0",
 "startPoint": {
  "x": 111.0,
  "y": 9.0,
  "headingDeg": 90,
  "locked": false
 },
 "lines": [
  {
   "id": "nf-0",
   "name": "1 DOWN_S1_1",
   "color": "#dc2626",
   "kind": "atomic",
   "locked": false,
   "endPoint": {
    "x": 111.0,
    "y": 20.0
   },
   "controlPoints": [
    {
     "x": 111.0,
     "y": 12.67
    },
    {
     "x": 111.0,
     "y": 16.33
    }
   ],
   "heading": {
    "type": "linear",
    "startDeg": 90,
    "endDeg": 90
   },
   "waitBeforeMs": 0,
   "waitBeforeName": "",
   "waitAfterMs": 0,
   "waitAfterName": ""
  },
  {
   "id": "nf-1",
   "name": "2 DOWN_S1_2",
   "color": "#dc2626",
   "kind": "atomic",
   "locked": false,
   "endPoint": {
    "x": 114.0,
    "y": 36.0
   },
   "controlPoints": [
    {
     "x": 112.0,
     "y": 25.33
    },
    {
     "x": 113.0,
     "y": 30.67
    }
   ],
   "heading": {
    "type": "linear",
    "startDeg": 90,
    "endDeg": 0
   },
   "waitBeforeMs": 0,
   "waitBeforeName": "",
   "waitAfterMs": 0,
   "waitAfterName": ""
  },
  {
   "id": "nf-2",
   "name": "3 DOWN_S1_3",
   "color": "#dc2626",
   "kind": "atomic",
   "locked": false,
   "endPoint": {
    "x": 117.0,
    "y": 54.0
   },
   "controlPoints": [
    {
     "x": 115.0,
     "y": 42.0
    },
    {
     "x": 116.0,
     "y": 48.0
    }
   ],
   "heading": {
    "type": "linear",
    "startDeg": 0,
    "endDeg": 270
   },
   "waitBeforeMs": 0,
   "waitBeforeName": "",
   "waitAfterMs": 0,
   "waitAfterName": ""
  },
  {
   "id": "nf-3",
   "name": "4 DOWN_S1_4",
   "color": "#dc2626",
   "kind": "atomic",
   "locked": false,
   "endPoint": {
    "x": 85.5,
    "y": 114.01
   },
   "controlPoints": [
    {
     "x": 117.88,
     "y": 59.25
    },
    {
     "x": 113.23,
     "y": 75.44
    },
    {
     "x": 130.41,
     "y": 114.11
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
   "id": "nf-4",
   "name": "5 STRAFE_TURN_1",
   "color": "#2563eb",
   "kind": "atomic",
   "locked": false,
   "endPoint": {
    "x": 103.1,
    "y": 115.01
   },
   "controlPoints": [
    {
     "x": 91.37,
     "y": 114.34
    },
    {
     "x": 97.23,
     "y": 114.68
    }
   ],
   "heading": {
    "type": "linear",
    "startDeg": 270,
    "endDeg": 0
   },
   "waitBeforeMs": 0,
   "waitBeforeName": "",
   "waitAfterMs": 0,
   "waitAfterName": ""
  },
  {
   "id": "nf-5",
   "name": "6 STRAFE_TURN_2",
   "color": "#2563eb",
   "kind": "atomic",
   "locked": false,
   "endPoint": {
    "x": 119.05,
    "y": 115.01
   },
   "controlPoints": [
    {
     "x": 108.42,
     "y": 115.01
    },
    {
     "x": 113.73,
     "y": 115.01
    }
   ],
   "heading": {
    "type": "linear",
    "startDeg": 0,
    "endDeg": 90
   },
   "waitBeforeMs": 0,
   "waitBeforeName": "",
   "waitAfterMs": 0,
   "waitAfterName": ""
  },
  {
   "id": "nf-6",
   "name": "7 STRAFE_3",
   "color": "#2563eb",
   "kind": "atomic",
   "locked": false,
   "endPoint": {
    "x": 122.0,
    "y": 115.01
   },
   "controlPoints": [
    {
     "x": 120.03,
     "y": 115.01
    },
    {
     "x": 121.02,
     "y": 115.01
    }
   ],
   "heading": {
    "type": "linear",
    "startDeg": 90,
    "endDeg": 90
   },
   "waitBeforeMs": 0,
   "waitBeforeName": "",
   "waitAfterMs": 300,
   "waitAfterName": "ALIGN"
  },
  {
   "id": "nf-7",
   "name": "8 ABOVE_TO_GARDEN",
   "color": "#f59e0b",
   "kind": "atomic",
   "locked": false,
   "endPoint": {
    "x": 129.5,
    "y": 132.99
   },
   "controlPoints": [
    {
     "x": 124.5,
     "y": 121.0
    },
    {
     "x": 127.0,
     "y": 126.99
    }
   ],
   "heading": {
    "type": "linear",
    "startDeg": 90,
    "endDeg": 90
   },
   "waitBeforeMs": 0,
   "waitBeforeName": "",
   "waitAfterMs": 3920,
   "waitAfterName": "INTAKE + SWEEP"
  },
  {
   "id": "nf-8",
   "name": "9 GARDEN_IN_TO_S2",
   "color": "#16a34a",
   "kind": "atomic",
   "locked": false,
   "endPoint": {
    "x": 85.5,
    "y": 32.53
   },
   "controlPoints": [
    {
     "x": 102.17,
     "y": 100.5
    },
    {
     "x": 142.03,
     "y": 33.17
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
   "id": "nf-9",
   "name": "10 S2_TO_PARK",
   "color": "#9333ea",
   "kind": "atomic",
   "locked": false,
   "endPoint": {
    "x": 133.43,
    "y": 28.02
   },
   "controlPoints": [
    {
     "x": 109.99,
     "y": 31.39
    },
    {
     "x": 95.18,
     "y": 20.82
    }
   ],
   "heading": {
    "type": "linear",
    "startDeg": 90,
    "endDeg": 0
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
  },
  {
   "kind": "path",
   "lineId": "nf-7"
  },
  {
   "kind": "path",
   "lineId": "nf-8"
  },
  {
   "kind": "path",
   "lineId": "nf-9"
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