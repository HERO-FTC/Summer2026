{
  "version": "2.0.0",
  "timestamp": "2026-12-06T04:55:42.7652103Z",
  "startPoint": {
    "x": 107,
    "y": 130,
    "locked": false,
    "headingDeg": 0
  },
  "lines": [
    {
      "id": "blue-garden-forward",
      "color": "#46a9ff",
      "name": "Straight garden sweep",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": "",
      "kind": "atomic",
      "endPoint": {
        "x": 133,
        "y": 130
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 0
      }
    },
    {
      "id": "blue-side-lane-entry",
      "color": "#f6ae51",
      "name": "Curve inward to clear the east flower",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": "",
      "kind": "atomic",
      "endPoint": {
        "x": 123,
        "y": 115
      },
      "controlPoints": [
        {
          "y": 130,
          "x": 123
        }
      ],
      "heading": {
        "degrees": 0,
        "type": "constant"
      }
    },
    {
      "id": "blue-low-side",
      "color": "#f6ae51",
      "name": "Strafe to the low shooting pose at 0 degrees",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": "",
      "kind": "atomic",
      "endPoint": {
        "x": 129.61822920989258,
        "y": 12.965028642267374
      },
      "controlPoints": [],
      "heading": {
        "degrees": 0,
        "type": "constant"
      }
    },
    {
      "kind": "atomic",
      "heading": {
        "type": "linear",
        "startDeg": 0,
        "endDeg": 180
      },
      "waitAfterName": "",
      "locked": false,
      "controlPoints": [],
      "color": "#ff775c",
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "name": "Low shooting pose: 180-degree turn",
      "endPoint": {
        "x": 129.61887647337832,
        "y": 12.95504961175434
      },
      "waitBeforeMs": 0,
      "id": "blue-low-side-end-turn"
    }
  ],
  "shapes": [],
  "sequence": [
    {
      "lineId": "blue-garden-forward",
      "kind": "path"
    },
    {
      "id": "blue-garden-hold",
      "locked": false,
      "name": "Hold at garden",
      "durationMs": 1000,
      "kind": "wait"
    },
    {
      "kind": "path",
      "lineId": "blue-side-lane-entry"
    },
    {
      "kind": "path",
      "lineId": "blue-low-side"
    },
    {
      "kind": "path",
      "lineId": "blue-low-side-end-turn"
    }
  ],
  "fieldPoints": [],
  "robot": {
    "forwardVelocity": 78.78337325449066,
    "strafeVelocity": 62.12118211321897,
    "aVelocity": 3.141592653589793,
    "kFriction": 0.1,
    "rLength": 17.25,
    "rWidth": 17,
    "drivetrainOffsetX": 0,
    "drivetrainOffsetY": 0,
    "safetyMargin": 1,
    "maxAcceleration": 30,
    "maxDeceleration": 30
  },
  "activePaths": []
}
