"""
weather — current conditions and a short forecast via Open-Meteo (no API key).

Two GETs: Open-Meteo's geocoder turns a place name into coordinates (cached),
then the forecast API returns current conditions plus today, tonight (hourly,
up to 8 in the morning) and tomorrow. With no place given, or "home", "here",
``configure(home=...)`` (the ``weather_location`` ROS param) is used.
Units follow ``configure(units=...)``: "fahrenheit" (default, with mph) or
"celsius" (with km/h). A failure is a clean ``{"error": ...}``.
"""
from datetime import datetime, timedelta

import requests

_GEO_URL = "https://geocoding-api.open-meteo.com/v1/search"
_FORECAST_URL = "https://api.open-meteo.com/v1/forecast"
_TIMEOUT = (3, 6)
_TRIES = 2          # about 1 request in 17 never got an answer (2026-12-18)
# Words for where he lives, not places: the geocoder takes "home" for Homyel,
# Belarus.
_HERE = {"home", "here", "my home", "our home", "my house", "our house", "the house",
         "house", "outside", "my location", "current location", "local", "nearby"}

_home = ""
_units = "fahrenheit"
_geo_cache = {}

# WMO weather interpretation codes, as Open-Meteo documents them.
_WMO = {
    0: "clear", 1: "mostly clear", 2: "partly cloudy", 3: "overcast",
    45: "foggy", 48: "foggy with rime", 51: "light drizzle", 53: "drizzle",
    55: "heavy drizzle", 56: "freezing drizzle", 57: "freezing drizzle",
    61: "light rain", 63: "rain", 65: "heavy rain", 66: "freezing rain",
    67: "freezing rain", 71: "light snow", 73: "snow", 75: "heavy snow",
    77: "snow grains", 80: "light showers", 81: "showers", 82: "heavy showers",
    85: "snow showers", 86: "heavy snow showers", 95: "thunderstorms",
    96: "thunderstorms with hail", 99: "thunderstorms with hail",
}


def configure(home="", units="fahrenheit"):
    global _home, _units
    _home = (home or "").strip()
    _units = "celsius" if str(units).lower().startswith("c") else "fahrenheit"


def _err(msg):
    return {"error": msg}


def _get(url, params):
    """GET as JSON, once more on a fresh connection when the first one hangs."""
    for left in reversed(range(_TRIES)):
        try:
            r = requests.get(url, params=params, timeout=_TIMEOUT)
            r.raise_for_status()
            return r.json()
        except (requests.exceptions.Timeout, requests.exceptions.ConnectionError):
            if not left:
                raise


def _splits(place):
    """(name, hint) candidates: "Portland, Oregon" -> ("Portland", "Oregon");
    without a comma, "Portland Oregon" tries the whole string, then each split
    ("Portland" + "Oregon"), since the geocoder only matches a bare name."""
    if "," in place:
        name, _, hint = place.partition(",")
        return [(name.strip(), hint.strip())]
    words = place.split()
    return [(place, "")] + [(" ".join(words[:i]), " ".join(words[i:]))
                            for i in range(len(words) - 1, 0, -1)]


def _geocode(place):
    key = place.lower()
    if key in _geo_cache:
        return _geo_cache[key]
    top = None
    for name, hint in _splits(place):
        rows = _get(_GEO_URL, {"name": name, "count": 10,
                               "language": "en"}).get("results") or []
        hint = hint.lower()
        if hint:
            rows = [x for x in rows if hint in " ".join(
                str(x.get(k, "")) for k in ("admin1", "country", "country_code")).lower()]
        if rows:
            top = rows[0]
            break
    if top is None:
        return None
    loc = {"lat": top["latitude"], "lon": top["longitude"],
           "name": ", ".join(str(top[k]) for k in ("name", "admin1") if top.get(k))}
    _geo_cache[key] = loc
    return loc


def _tonight(data, deg, speed):
    """What the hours from 18:00 (or from now) to 8 in the morning bring; None
    without hourly data."""
    hours, cur = data.get("hourly") or {}, data.get("current") or {}
    try:
        now = datetime.fromisoformat(cur["time"])
        start = now.replace(hour=18, minute=0)
        end = now.replace(hour=8, minute=0)
        if now.hour < 8:
            start = now                 # still the same night
        else:
            end += timedelta(days=1)
        start = max(start, now).replace(minute=0)
        at = [i for i, t in enumerate(hours["time"])
              if start <= datetime.fromisoformat(t) <= end]

        def top(name, pick=max):
            return round(pick(hours[name][i] for i in at if hours[name][i] is not None))
        return {"low": f"{top('temperature_2m', min)}{deg}",
                "strongest_wind": f"{top('wind_speed_10m')} {speed}",
                "strongest_gusts": f"{top('wind_gusts_10m')} {speed}",
                "chance_of_rain": f"{top('precipitation_probability')}%"}
    except (KeyError, IndexError, TypeError, ValueError):
        return None


def _weather(params):
    place = (params.get("place") or "").strip()
    if not place or place.lower().strip(" .") in _HERE:
        place = _home
    if not place:
        return _err("I don't know which town I live in. Ask them which city, then call "
                    "weather again with that place.")
    try:
        loc = _geocode(place)
        if loc is None:
            return _err(f"I couldn't find a place called {place}.")
        imperial = _units == "fahrenheit"
        speed = "mph" if imperial else "km/h"
        data = _get(_FORECAST_URL, {
            "latitude": loc["lat"], "longitude": loc["lon"],
            "current": "temperature_2m,apparent_temperature,weather_code,"
                       "wind_speed_10m,precipitation",
            "daily": "weather_code,temperature_2m_max,temperature_2m_min,"
                     "precipitation_probability_max",
            "hourly": "temperature_2m,wind_speed_10m,wind_gusts_10m,"
                      "precipitation_probability",
            "timezone": "auto", "forecast_days": 2,
            "temperature_unit": _units,
            "wind_speed_unit": "mph" if imperial else "kmh",
        })
    except requests.exceptions.RequestException as e:
        return _err(f"the weather service isn't reachable ({type(e).__name__}).")
    cur, day = data.get("current", {}), data.get("daily", {})
    deg = "F" if imperial else "C"

    def daily(i):
        return {"conditions": _WMO.get(day["weather_code"][i], "unknown"),
                "high": f"{round(day['temperature_2m_max'][i])}{deg}",
                "low": f"{round(day['temperature_2m_min'][i])}{deg}",
                "chance_of_rain": f"{day['precipitation_probability_max'][i]}%"}
    tonight = _tonight(data, deg, speed)
    try:
        return {
            "place": loc["name"],
            "now": {"conditions": _WMO.get(cur.get("weather_code"), "unknown"),
                    "temperature": f"{round(cur['temperature_2m'])}{deg}",
                    "feels_like": f"{round(cur['apparent_temperature'])}{deg}",
                    "wind": f"{round(cur['wind_speed_10m'])} {speed}"},
            "today": daily(0),
            **({"tonight": tonight} if tonight else {}),
            "tomorrow": daily(1),
        }
    except (KeyError, IndexError, TypeError):
        return _err("the weather service returned something unexpected.")


_TOOLS = [
    {
        "name": "weather",
        "description": "Current weather and the forecast for today, tonight (low, "
                       "wind, rain) and tomorrow. Leave place out for home.",
        "parameters": {
            "type": "object",
            "properties": {"place": {"type": "string"}},
            "required": [],
        },
    },
]


def list_tools():
    return list(_TOOLS)


def call_tool(name, arguments):
    if name != "weather":
        return _err(f"unknown tool: {name}")
    return _weather(arguments or {})
