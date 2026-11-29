# iPhone automation: tell the charger bot when the phone is charging

Version 2026-11-29. For the MagSafe charger project (`projects/magsafe_charger`).

## What this does

When you put your iPhone on the MagSafe charger (or take it off), an iPhone Shortcuts
automation sends one web request to our program on the Mac. The program:

1. remembers the phone's state (charging or not, battery %), shown in Telegram `/status`;
2. sends a Telegram message to the team, e.g. "Phone A: charging (57%)";
3. when the bot runs with `CHARGER_CHECK=phone`, uses this event as the "charger is attached"
   check after the arm places the charger, instead of the camera.

```
iPhone "Charger connected" automation --HTTP GET--> Mac :8790 (charger/phone_status.py)
        --> phone status (/status) --> Telegram notice --> arm's attach check
```

Why a web request and not a Telegram message: a Shortcut can only post *as the bot*, and a
Telegram bot never receives its own messages. So the phone talks to our program directly,
protected by a secret token.

## Links

| What | Where |
|---|---|
| Telegram bot | https://t.me/magsafebot_bot |
| Phone event server (Mac, venue Wi-Fi) | `http://192.168.100.120:8790/phone` |
| Phone event server (Mac, Tailscale) | `http://100.118.249.71:8790/phone` |
| Apple's Shortcuts user guide | https://support.apple.com/guide/shortcuts/welcome/ios |

The Mac's Wi-Fi address can change if it reconnects. Check it on the Mac with
`ipconfig getifaddr en0`.

## Phones

| Phone | Owner | `phone=` |
|---|---|---|
| A | Dmitrii (@dimaextra) | `A` |
| B | Yt (@Akirakaizen) | `B` |

## The URLs

`<TOKEN>` is `PHONE_EVENT_TOKEN` from the git-ignored `.env` in `projects/magsafe_charger`.
Ask Dmitrii for it, or use `docs/iphone_automation_setup.local.md` on his Mac, which has the
URLs filled in. Never commit or post the token.

| Automation | URL (phone A shown; use `phone=B` for Yt) |
|---|---|
| Charger: power **Connects** | `http://192.168.100.120:8790/phone?token=<TOKEN>&phone=A&event=charging&battery=` + **Battery Level** |
| Charger: power **Disconnects** | `http://192.168.100.120:8790/phone?token=<TOKEN>&phone=A&event=not_charging&battery=` + **Battery Level** |
| Manual test (Safari) | `http://192.168.100.120:8790/phone?token=<TOKEN>&phone=A&event=charging&battery=50` |

Parameters: `phone` = A or B. `event` = `charging`, `not_charging` or `battery` (battery only,
no state change). `battery` = 0-100, optional. Answers: `ok`, `forbidden` (wrong token), or a
400 error explaining what's wrong.

## Before you start

1. The iPhone is on the **same Wi-Fi as the Mac** (or both run Tailscale; then use the
   `100.118.249.71` address).
2. The bot is running on the Mac (no arm or station needed):
   ```
   cd ~/Documents/BH1/Robot_Learning/projects/magsafe_charger
   export UV_PROJECT_ENVIRONMENT=~/Documents/BH1/Robot_Learning/envs/magsafe_charger
   uv run python -u -m charger.run --level 0 --telegram
   ```
   It prints `[phone] listening on :8790` and `[telegram] polling, 3 allowed chat(s)`.
3. Getting the URL onto the iPhone without typing the token: copy it on the Mac and paste
   on the iPhone (Universal Clipboard, same Apple ID, Bluetooth + Wi-Fi on), or AirDrop the
   `.local.md` file.

## Step 0: check the phone can reach the Mac (1 minute)

1. On the iPhone open **Safari**, paste the **manual test** URL and open it.
2. The page shows `ok`. Telegram shows "Phone A: charging (50%)". The bot's terminal shows
   `[phone] A charging battery=50`.
3. If macOS asks whether **python** may accept incoming network connections, click **Allow**.
4. If the page never loads: the phone and Mac aren't on the same network. Try the Tailscale
   URL with Tailscale running on the iPhone.

## Automation 1: charger connected -> "charging"

1. Open the **Shortcuts** app and go to the **Automation** tab (bottom).
2. Tap **+** (or **New Automation**).
3. Scroll down and choose **Charger**.
4. Under **When power**, choose **Connects** (newer iOS; older iOS calls it **Is Connected**).
   Don't pick "Connects or Disconnects": one automation can't tell which happened.
   On the same screen choose **Run Immediately** and turn **Notify When Run** off.
5. Tap **Next**. Newer iOS opens an action **search window** directly (older iOS first
   shows **New Blank Automation**: tap it, then **Add Action**).
6. In the search window type **Get Battery Level** and tap it.
7. Tap the search bar at the bottom (**Search Actions**), type **Get Contents of URL**, and
   tap it. It is added below Get Battery Level.
8. Tap the URL field and paste the **Connects** URL (it ends with `battery=`).
9. With the cursor right after `battery=`, tap the **Battery Level** variable in the bar above
   the keyboard (the output of step 6). The URL now ends with a blue *Battery Level* chip.
10. Leave **Method** as GET. Tap **Done**.

## Automation 2: charger disconnected -> "not_charging"

Same as Automation 1, with two changes:

- step 4: under **When power**, choose **Disconnects** (older iOS: **Is Disconnected**);
- step 8: paste the **Disconnects** URL (`event=not_charging`).

## Test it

| Do | Expect in Telegram |
|---|---|
| Put the phone on the MagSafe charger | "Phone A: charging (NN%)" |
| Take it off | "Phone A: not charging (NN%)" |
| Send `/status` | `phones: A: charging NN%` (or `not charging`) |

## Use it as the arm's attach check

Start the bot with the phone check instead of the camera:

```
CHARGER_CHECK=phone uv run python -u -m charger.run --level 0 --telegram
```

After the arm places the charger, the cycle waits up to 20 s (`PHONE_ACK_TIMEOUT` in
`charger/config.py`) for a "charging" event from that phone. An event up to 20 s *before*
the check also counts (`PHONE_ACK_GRACE`), because the phone reports as soon as the magnet
connects, while the arm is still moving away. If nothing arrives, the cycle stops and
replies "attach check FAILED, please look".

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| Safari: page doesn't load | Different network, Mac asleep, or bot not running. Check `ipconfig getifaddr en0` and the bot terminal. |
| `forbidden` | Token wrong or cut off. Paste it again from `.env`. |
| `phone must be one of ['A', 'B']...` | Typo in `phone=` or `event=`. |
| Works in Safari, not on the charger | Automation set to "Ask Before Running", or the Battery Level chip missing. Open the automation and check. |
| No Telegram message, but the terminal shows `[phone] ...` | Bot started without `--telegram`, or your chat isn't in `TELEGRAM_ALLOWED_CHATS`. |
| Battery shows as nothing | The URL ends with the literal text `battery=` but no Battery Level chip. |

Guesses, not yet checked on an iPhone: the exact Shortcuts menu labels above (they change
a little between iOS versions), and that "Charger Is Connected" fires for MagSafe the same
way as for a cable. The server side is tested on the Mac with curl.

## Later (parked 2026-11-29): periodic battery report

Idea: a third automation sends the battery level on a timer, so `/status` stays fresh.
The server already accepts it: same URL with `event=battery&battery=` + **Battery Level**
(updates the battery % without changing charging state, and sends no Telegram message).
Open question: iOS Personal Automations trigger on a *time of day*, not "every N minutes"
(guess, to check on the phone); options are several time-of-day automations, or the
**Battery Level** trigger ("rises above / falls below N%").
