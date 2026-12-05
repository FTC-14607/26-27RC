{
 "version": "2.0.0",
 "startPoint": {
  "x": 56,
  "y": 9.06,
  "headingDeg": 90,
  "locked": false
 },
 "lines": [
  {
   "id": "line-14607-0",
   "color": "#dc2626",
   "name": "1 Preload -> shoot BOTTOM cell (tip 1)",
   "locked": false,
   "waitBeforeMs": 0,
   "waitAfterMs": 200,
   "waitBeforeName": "",
   "waitAfterName": "SHOOT",
   "kind": "atomic",
   "endPoint": {
    "x": 56.85,
    "y": 28.99
   },
   "controlPoints": [],
   "heading": {
    "type": "linear",
    "startDeg": 90,
    "endDeg": 90
   }
  },
  {
   "id": "line-14607-1",
   "color": "#f59e0b",
   "name": "2 -> GARDEN pickup",
   "locked": false,
   "waitBeforeMs": 0,
   "waitAfterMs": 500,
   "waitBeforeName": "",
   "waitAfterName": "INTAKE",
   "kind": "atomic",
   "endPoint": {
    "x": 11.28,
    "y": 11.01
   },
   "controlPoints": [
    {
     "x": 57.17,
     "y": 29.05
    },
    {
     "x": 11.28,
     "y": 17.01
    }
   ],
   "heading": {
    "type": "linear",
    "startDeg": 90,
    "endDeg": 270
   }
  },
  {
   "id": "line-14607-2",
   "color": "#22c55e",
   "name": "3 GARDEN -> shoot TOP cell",
   "locked": false,
   "waitBeforeMs": 0,
   "waitAfterMs": 200,
   "waitBeforeName": "",
   "waitAfterName": "SHOOT",
   "kind": "atomic",
   "endPoint": {
    "x": 57.26,
    "y": 112.47
   },
   "controlPoints": [
    {
     "x": 48.38,
     "y": 31.76
    },
    {
     "x": 3.91,
     "y": 98.45
    }
   ],
   "heading": {
    "type": "linear",
    "startDeg": 270,
    "endDeg": 270
   }
  },
  {
   "id": "line-14607-3",
   "color": "#3b82f6",
   "name": "4 -> LEFT FLOWER pickup",
   "locked": false,
   "waitBeforeMs": 0,
   "waitAfterMs": 500,
   "waitBeforeName": "",
   "waitAfterName": "INTAKE",
   "kind": "atomic",
   "endPoint": {
    "x": 12.23,
    "y": 48.34
   },
   "controlPoints": [
    {
     "x": 18.1,
     "y": 117.8
    },
    {
     "x": 18.24,
     "y": 48.34
    }
   ],
   "heading": {
    "type": "linear",
    "startDeg": 270,
    "endDeg": 180
   }
  },
  {
   "id": "line-14607-4",
   "color": "#a855f7",
   "name": "5 LEFT FLOWER -> shoot TOP cell",
   "locked": false,
   "waitBeforeMs": 0,
   "waitAfterMs": 200,
   "waitBeforeName": "",
   "waitAfterName": "SHOOT",
   "kind": "atomic",
   "endPoint": {
    "x": 57.26,
    "y": 112.47
   },
   "controlPoints": [
    {
     "x": 15.45,
     "y": 67.38
    },
    {
     "x": 25.05,
     "y": 116.75
    }
   ],
   "heading": {
    "type": "linear",
    "startDeg": 180,
    "endDeg": 270
   }
  },
  {
   "id": "line-14607-5",
   "color": "#14b8a6",
   "name": "6 -> TOP FLOWER pickup",
   "locked": false,
   "waitBeforeMs": 0,
   "waitAfterMs": 500,
   "waitBeforeName": "",
   "waitAfterName": "INTAKE",
   "kind": "atomic",
   "endPoint": {
    "x": 45.67,
    "y": 129.88
   },
   "controlPoints": [
    {
     "x": 53.4,
     "y": 118.27
    },
    {
     "x": 45.67,
     "y": 117.88
    }
   ],
   "heading": {
    "type": "linear",
    "startDeg": 270,
    "endDeg": 90
   }
  },
  {
   "id": "line-14607-6",
   "color": "#ec4899",
   "name": "7 TOP FLOWER -> shoot TOP cell (tip 2)",
   "locked": false,
   "waitBeforeMs": 0,
   "waitAfterMs": 200,
   "waitBeforeName": "",
   "waitAfterName": "SHOOT",
   "kind": "atomic",
   "endPoint": {
    "x": 57.26,
    "y": 112.47
   },
   "controlPoints": [
    {
     "x": 49.53,
     "y": 124.08
    },
    {
     "x": 53.4,
     "y": 118.27
    }
   ],
   "heading": {
    "type": "linear",
    "startDeg": 90,
    "endDeg": 270
   }
  },
  {
   "id": "line-14607-7",
   "color": "#eab308",
   "name": "8 -> PARK in LOADING ZONE",
   "locked": false,
   "waitBeforeMs": 0,
   "waitAfterMs": 0,
   "waitBeforeName": "",
   "waitAfterName": "",
   "kind": "atomic",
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
   }
  }
 ],
 "shapes": [],
 "sequence": [
  {
   "kind": "path",
   "lineId": "line-14607-0"
  },
  {
   "kind": "path",
   "lineId": "line-14607-1"
  },
  {
   "kind": "path",
   "lineId": "line-14607-2"
  },
  {
   "kind": "path",
   "lineId": "line-14607-3"
  },
  {
   "kind": "path",
   "lineId": "line-14607-4"
  },
  {
   "kind": "path",
   "lineId": "line-14607-5"
  },
  {
   "kind": "path",
   "lineId": "line-14607-6"
  },
  {
   "kind": "path",
   "lineId": "line-14607-7"
  }
 ],
 "fieldPoints": [],
 "robot": {
  "forwardVelocity": 60.8,
  "strafeVelocity": 51.8,
  "aVelocity": 3.141592653589793,
  "kFriction": 0.1,
  "rLength": 18,
  "rWidth": 18,
  "drivetrainOffsetX": 0,
  "drivetrainOffsetY": 0,
  "safetyMargin": 1,
  "maxAcceleration": 60,
  "maxDeceleration": 60
 }
}