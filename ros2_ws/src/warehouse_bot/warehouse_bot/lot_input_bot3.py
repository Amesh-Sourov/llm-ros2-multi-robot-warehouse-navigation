#!/usr/bin/env python3
"""
lot_input_bot3.py

Natural-language command input for warehouse Bot 3.

Features:
- Groq-powered natural-language command parsing (openai/gpt-oss-20b)
- Fuzzy local recognition: partial words, typos, missing letters
  ("gre", "grn", "gren", "yel", "ylw", "blu", "orgin" ...)
- "go back" logic: returns to the previous destination
- Offline fallback when Groq is unreachable or returns nothing
- Session conversation memory (capped to the most recent messages)
- Destinations: red, green, blue, yellow, origin
- Multiple destinations: "go to blue then green"
- Stop/halt/cancel support
- Duplicate command filtering
- Live robot status messages (ROS spins in a background thread)
- ROS 2 namespace: /bot3
- Publishes to /bot3/target_lot
- Subscribes to /bot3/lot_status

The Groq API key is hardcoded below (GROQ_API_KEY).
"""

import difflib
import os
import re
import threading
from dotenv import load_dotenv
import requests
import rclpy

from rclpy.node import Node
from std_msgs.msg import String


# ---------------------------------------------------------
# CONFIGURATION
# ---------------------------------------------------------

BOT_NAMESPACE = "bot3"

# Hardcoded Groq API key
GROQ_API_KEY = os.getenv("GROQ_API_KEY")

# Ordered so prefix matching is deterministic
LOT_NAMES = ["red", "green", "blue", "yellow", "origin"]

VALID_LOTS = set(LOT_NAMES)

STOP_WORD = "stop"

GROQ_MODEL = "openai/gpt-oss-20b"

GROQ_URL = (
    "https://api.groq.com/openai/v1/chat/completions"
)

GROQ_TIMEOUT_SEC = 8

# Maximum number of remembered messages (user + assistant)
MAX_HISTORY_MESSAGES = 40

# Exact aliases, abbreviations and common misspellings
LOCAL_ALIASES = {
    "red": "red", "r": "red", "rd": "red", "reed": "red",
    "green": "green", "g": "green", "gr": "green", "gre": "green",
    "grn": "green", "gren": "green", "grean": "green",
    "blue": "blue", "b": "blue", "bl": "blue", "blu": "blue",
    "blew": "blue",
    "yellow": "yellow", "y": "yellow", "ye": "yellow",
    "yel": "yellow", "ylw": "yellow", "yelow": "yellow",
    "origin": "origin", "o": "origin", "ori": "origin",
    "orig": "origin", "orgin": "origin", "originn": "origin",
    "orgn": "origin", "home": "origin", "start": "origin",
    "starting": "origin", "started": "origin",
}

LOCAL_STOP_WORDS = {
    "stop", "stp", "halt", "wait", "cancel", "freeze",
    "pause", "abort", "stay", "hold",
}

# Words that negate the lot that follows ("not blue", "avoid red")
NEGATORS = {
    "not", "dont", "don", "never", "avoid", "except",
    "without", "skip", "nope",
}

# Words that end a negation ("not blue but green")
CONJUNCTIONS = {"then", "and", "but", "instead", "rather"}

LOCAL_REPEAT_WORDS = {"again", "there", "last"}

# Common command words that must never be fuzzy-matched to a lot
FILLER_WORDS = {
    "go", "to", "the", "and", "then", "me", "take", "drive", "head",
    "over", "lot", "please", "now", "visit", "next", "after", "that",
    "bot", "robot", "move", "navigate", "proceed", "return", "come",
    "where", "you", "we", "there", "again", "previous", "last",
    "back", "before", "earlier", "place", "destination", "one",
    "area", "zone", "spot", "for", "from", "with", "into", "also",
}

# Words meaning "return to the previous destination"
BACK_WORDS = {"back", "previous", "before", "earlier"}

# Returned by parse_command when the input was handled
# locally and nothing should be published
NO_ACTION = "__no_action__"

PROMPT = "\n[bot3] Enter command: "


# ---------------------------------------------------------
# GROQ SYSTEM PROMPT
# ---------------------------------------------------------

SYSTEM_PROMPT = """
You convert natural-language instructions into robot
navigation commands.

Valid destinations:
red
green
blue
yellow
origin

Return ONLY one valid destination, a comma-separated
sequence of valid destinations, or the word stop.

UNDERSTAND ANYTHING THAT RESEMBLES A DESTINATION:

Short forms, first letters, partial words, missing letters,
typos, and phonetic spellings all count. Always choose the
closest valid destination. Examples:

Red: r, rd, re, reed, red lot
Green: g, gr, gre, grn, gren, grean, gren lot, green lot
Blue: b, bl, blu, blew, bloo, blue lot
Yellow: y, ye, yel, ylw, yelow, yello, yellow lot
Origin: o, ori, orig, orgin, originn, home, start,
starting point, where you started, beginning

NATURAL LANGUAGE EXAMPLES:

"go to green" -> green
"gre" -> green
"grn" -> green
"yel" -> yellow
"take me to the red lot" -> red
"drive to b" -> blue
"head over to y" -> yellow
"go home" -> origin
"return to origin" -> origin
"come back home" -> origin
"go where you started" -> origin

MULTIPLE DESTINATIONS:

"go to blue then green then red"
-> blue,green,red

"visit red and then yellow"
-> red,yellow

"yel then grn"
-> yellow,green

CONTEXT:

Every request starts with a CURRENT STATE message that gives
the robot's last destination and previous destination.
Use it, and the conversation history, to resolve references
such as:
- "go to the previous place"
- "go back to the last destination"
- "go there again"
- "go where we were before"

STOP:

"stop", "halt", "wait", "cancel", "freeze", "pause",
"stay", "stay here", "hold position"
-> stop

NEGATION:

If the user says NOT to go somewhere, never return that
destination. If nothing else is requested, the robot should
stay where it is, so return stop.

"not blue" -> stop
"don't go to blue" -> stop
"avoid red" -> stop
"go to green not blue" -> green
"not blue but green" -> green

Return none ONLY when nothing in the instruction resembles
a destination or a stop request. Do not invent destinations.

Return no explanations, punctuation, or additional text.
"""


# ---------------------------------------------------------
# FUZZY LOT MATCHING
# ---------------------------------------------------------

def is_subsequence(small, big):
    """True if the letters of `small` appear in order inside `big`."""

    iterator = iter(big)

    return all(char in iterator for char in small)


def fuzzy_lot(token):
    """Map a single word to a lot name, or None."""

    if token in LOCAL_ALIASES:
        return LOCAL_ALIASES[token]

    if token in FILLER_WORDS or len(token) < 3:
        return None

    # Partial words: "yel", "gree", "oriin" prefixes
    for lot in LOT_NAMES:
        if lot.startswith(token):
            return lot

    # Missing vowels / letters: "grn", "ylw", "blu"
    for lot in LOT_NAMES:
        if (
            token[0] == lot[0]
            and is_subsequence(token, lot)
        ):
            return lot

    # Misspellings: "yelloww", "grene", "orijin"
    if len(token) >= 4:

        for lot in LOT_NAMES:

            ratio = difflib.SequenceMatcher(
                None, token, lot
            ).ratio()

            if ratio >= 0.75:
                return lot

    return None


def analyze(text):
    """
    Split an instruction into:
      positive - lots the user wants to visit, in order
      negated  - lots the user said NOT to visit ("not blue")
      stop     - True if an (un-negated) stop word was used
    """

    tokens = re.findall(r"[a-z]+", text.lower())

    positive = []
    negated = set()
    stop = False
    pending_negation = False

    for token in tokens:

        if token in NEGATORS:
            pending_negation = True
            continue

        if token in CONJUNCTIONS:
            pending_negation = False
            continue

        if token in LOCAL_STOP_WORDS:

            if not pending_negation:
                stop = True

            pending_negation = False
            continue

        lot = fuzzy_lot(token)

        if lot is not None:

            if pending_negation:
                negated.add(lot)
            else:
                positive.append(lot)

            pending_negation = False

    return positive, negated, stop


# ---------------------------------------------------------
# BOT 3 INPUT NODE
# ---------------------------------------------------------

class LotInputBot3(Node):

    def __init__(self):

        super().__init__(
            "lot_input_bot3",
            namespace=BOT_NAMESPACE
        )

        # ROS 2 publisher and subscriber
        self.pub = self.create_publisher(
            String,
            "target_lot",
            10
        )

        self.create_subscription(
            String,
            "lot_status",
            self.status_cb,
            10
        )

        # Hardcoded API key
        self.api_key = GROQ_API_KEY

        if not self.api_key:
            raise RuntimeError(
                "GROQ_API_KEY is empty"
            )

        # Configure the HTTP session
        self.session = requests.Session()

        self.session.headers.update({
            "Authorization": f"Bearer {self.api_key}",
            "Content-Type": "application/json",
        })

        # Conversation memory
        self.history = []

        # Navigation command filtering
        self.last_target = None
        self.previous_target = None
        self.is_stopped = True

        self.get_logger().info(
            "[bot3] Natural-language command interface ready."
        )

        self.get_logger().info(
            "Destinations: red, green, blue, yellow, origin"
        )

        self.get_logger().info(
            "Examples: 'go to green', 'yel', 'go home', "
            "'go back', 'stop'"
        )

        self.get_logger().info(
            "Type 'quit' to exit."
        )

    # -----------------------------------------------------
    # NAVIGATION STATUS
    # -----------------------------------------------------

    def show(self, *lines):
        """Print status lines, then redraw the input prompt."""

        print()

        for line in lines:
            print(line)

        print(PROMPT, end="", flush=True)

    def status_cb(self, msg):

        data = msg.data

        if data.startswith("reached:"):

            destination = data.split(":", 1)[1]

            lines = [
                f"[bot3] Destination reached: {destination}"
            ]

            # Offer the way back once the final target is reached
            if (
                destination == self.last_target
                and self.previous_target
            ):
                lines.append(
                    f"[bot3] Say 'go back' to return to "
                    f"{self.previous_target}."
                )

            self.show(*lines)

        elif data.startswith("heading_to:"):

            destination = data.split(":", 1)[1]

            self.show(f"[bot3] Navigating to: {destination}")

        elif data.startswith("unknown_lot:"):

            destination = data.split(":", 1)[1]

            # Allow the same command to be retried
            self.is_stopped = True

            self.show(f"[bot3] Unknown destination: {destination}")

        elif data.startswith("failed:"):

            destination = data.split(":", 1)[1]

            # Allow the same command to be retried
            self.is_stopped = True

            self.show(f"[bot3] Navigation failed: {destination}")

        elif data.startswith("waiting_for_lot:"):

            destination = data.split(":", 1)[1]

            self.show(
                f"[bot3] Destination occupied. "
                f"Waiting for {destination}."
            )

        elif data.startswith("waiting:"):

            duration = data.split(":", 1)[1]

            self.show(
                f"[bot3] Waiting {duration} seconds "
                f"before the next destination."
            )

        elif data.startswith("canceled:"):

            destination = data.split(":", 1)[1]

            self.is_stopped = True

            self.show(f"[bot3] Navigation canceled: {destination}")

        elif data.startswith("stopped:"):

            self.is_stopped = True

            self.show("[bot3] Robot stopped and holding position.")

    # -----------------------------------------------------
    # LOCAL (FUZZY / OFFLINE) PARSER
    # -----------------------------------------------------

    def local_parse(self, user_text):

        positive, negated, stop = analyze(user_text)

        if stop:
            return STOP_WORD

        if positive:
            return ",".join(positive)

        # "not blue" -> do not go anywhere, stay put
        if negated:
            return STOP_WORD

        tokens = re.findall(r"[a-z]+", user_text.lower())

        if (
            self.last_target
            and any(token in LOCAL_REPEAT_WORDS for token in tokens)
        ):
            return self.last_target

        return None

    # -----------------------------------------------------
    # GROQ REQUEST
    # -----------------------------------------------------

    def ask_groq(self, user_text):
        """Return Groq's cleaned reply, or None if the call failed."""

        state = (
            "CURRENT STATE: "
            f"last destination = {self.last_target or 'none'}; "
            f"previous destination = {self.previous_target or 'none'}; "
            "starting point = origin."
        )

        messages = [
            {
                "role": "system",
                "content": SYSTEM_PROMPT,
            },
            {
                "role": "system",
                "content": state,
            },
        ]

        # Include conversation history for contextual commands
        messages.extend(self.history)

        messages.append({
            "role": "user",
            "content": user_text,
        })

        payload = {
            "model": GROQ_MODEL,
            "temperature": 0,
            "max_tokens": 400,
            "reasoning_effort": "low",
            "messages": messages,
        }

        try:

            response = self.session.post(
                GROQ_URL,
                json=payload,
                timeout=GROQ_TIMEOUT_SEC,
            )

            response.raise_for_status()

            reply = (
                response.json()["choices"][0]
                ["message"]["content"]
            )

            return reply.strip().lower().strip(
                ".!,'\" \n\t"
            )

        except requests.RequestException as error:

            self.get_logger().error(
                f"Groq API request failed: {error}"
            )

            error_response = getattr(error, "response", None)

            if error_response is not None:
                self.get_logger().error(
                    f"API response: {error_response.text[:1000]}"
                )

        except (
            KeyError,
            IndexError,
            ValueError,
            TypeError,
            AttributeError,
        ) as error:

            self.get_logger().error(
                f"Could not interpret Groq response: {error}"
            )

        return None

    # -----------------------------------------------------
    # REPLY VALIDATION
    # -----------------------------------------------------

    def normalize(self, reply):
        """Return a valid command string, or None."""

        if reply == STOP_WORD:
            return STOP_WORD

        if reply == "none":
            return None

        legs = [
            leg.strip()
            for leg in reply.split(",")
        ]

        if not legs or not all(leg in VALID_LOTS for leg in legs):

            self.get_logger().warning(
                f"Groq returned an invalid destination: {reply}"
            )

            return None

        return ",".join(legs)

    # -----------------------------------------------------
    # "GO BACK" HANDLING AND MEMORY
    # -----------------------------------------------------

    def resolve_back(self, user_text):
        """
        Handle 'go back' / 'previous place' locally.
        Returns (handled, result).
        """

        tokens = re.findall(r"[a-z]+", user_text.lower())

        if not any(token in BACK_WORDS for token in tokens):
            return False, None

        # "go back to blue", "come back home", "stop going back"
        if any(
            fuzzy_lot(token) is not None or token in LOCAL_STOP_WORDS
            for token in tokens
            if token not in BACK_WORDS
        ):
            return False, None

        if self.previous_target is None:

            print(
                "[bot3] There is no previous destination "
                "to go back to yet."
            )

            return True, None

        return True, self.previous_target

    def remember(self, user_text, result):

        self.history.append({
            "role": "user",
            "content": user_text,
        })

        self.history.append({
            "role": "assistant",
            "content": result if result is not None else "none",
        })

        if len(self.history) > MAX_HISTORY_MESSAGES:
            self.history = self.history[-MAX_HISTORY_MESSAGES:]

    # -----------------------------------------------------
    # NEGATION ("not blue" -> stay where you are)
    # -----------------------------------------------------

    def apply_negation(self, user_text, result):

        positive, negated, stop_requested = analyze(user_text)

        # An explicit stop word with no destination always stops
        if stop_requested and not positive:
            return STOP_WORD

        if not negated:
            return result

        if result is not None and result != STOP_WORD:

            legs = [
                leg
                for leg in result.split(",")
                if leg not in negated
            ]

            result = ",".join(legs) if legs else None

        if result is None:
            result = STOP_WORD

        if result == STOP_WORD and not stop_requested:

            print(
                "[bot3] Understood - not going to "
                f"{', '.join(sorted(negated))}. "
                "Staying where it is now."
            )

        return result

    # -----------------------------------------------------
    # COMMAND PARSER
    # -----------------------------------------------------

    def parse_command(self, user_text):

        # "go back" -> previous destination (resolved locally)
        handled, back_result = self.resolve_back(user_text)

        if handled:

            if back_result is None:
                return NO_ACTION

            self.remember(user_text, back_result)

            return back_result

        tokens = re.findall(r"[a-z]+", user_text.lower())

        result = None

        # One-word input ("gre", "yel", "grn"): resolve instantly
        # without waiting for the network.
        if len(tokens) == 1:

            local = self.local_parse(user_text)

            if local is not None:
                result = self.normalize(local)

        # Otherwise ask Groq, then fall back to the local parser
        if result is None:

            reply = self.ask_groq(user_text)

            if reply is None:

                print("[bot3] Groq unavailable - used offline parser.")

            else:

                result = self.normalize(reply)

            if result is None:

                local = self.local_parse(user_text)

                if local is not None:
                    result = self.normalize(local)

        # "not blue" -> never go to blue; stay put if nothing else
        result = self.apply_negation(user_text, result)

        # Remember the exchange for contextual commands
        self.remember(user_text, result)

        return result

    # -----------------------------------------------------
    # FILTER DUPLICATE COMMANDS
    # -----------------------------------------------------

    def semantic_filter(self, result):

        if result == STOP_WORD:
            return result

        legs = result.split(",")

        # Remove consecutive duplicate destinations
        deduplicated = []

        for destination in legs:

            if (
                not deduplicated
                or destination != deduplicated[-1]
            ):
                deduplicated.append(destination)

        result = ",".join(deduplicated)

        # Ignore repeated single-destination commands
        if (
            len(deduplicated) == 1
            and deduplicated[0] == self.last_target
            and not self.is_stopped
        ):

            print(
                f"[bot3] Already heading to or at "
                f"'{deduplicated[0]}'. Ignoring duplicate."
            )

            return None

        return result

    # -----------------------------------------------------
    # MAIN INPUT LOOP
    # -----------------------------------------------------

    def run(self):

        # ROS callbacks (status messages) are handled by the
        # background spin thread started in main().

        while rclpy.ok():

            try:

                command = input(PROMPT).strip()

            except (EOFError, KeyboardInterrupt):

                print("\n[bot3] Exiting command interface.")

                break

            if not command:
                continue

            if command.lower() == "quit":
                break

            # Parse natural language
            result = self.parse_command(command)

            if result == NO_ACTION:
                continue

            if result is None:

                print(
                    "[bot3] Could not resolve that command. "
                    "Try 'go to green', 'go home', 'go back' "
                    "or 'stop'."
                )

                continue

            # Filter duplicates
            filtered = self.semantic_filter(result)

            if filtered is None:
                continue

            result = filtered

            # Stop the robot
            if result == STOP_WORD:

                self.pub.publish(
                    String(data=STOP_WORD)
                )

                self.get_logger().info(
                    "[bot3] Stop command published."
                )

                self.is_stopped = True

                continue

            # Publish the target or destination sequence
            self.pub.publish(
                String(data=result)
            )

            self.get_logger().info(
                f"[bot3] Target published: {result}"
            )

            final_target = result.split(",")[-1]

            # Remember where we came from for "go back"
            if (
                self.last_target is not None
                and final_target != self.last_target
            ):
                self.previous_target = self.last_target

            self.last_target = final_target

            self.is_stopped = False

    # -----------------------------------------------------
    # CLEANUP
    # -----------------------------------------------------

    def destroy_node(self):

        self.session.close()

        super().destroy_node()


# ---------------------------------------------------------
# ENTRY POINT
# ---------------------------------------------------------

def spin_in_background(node):

    try:
        rclpy.spin(node)
    except Exception:
        # Raised when rclpy shuts down while spinning
        pass


def main(args=None):

    rclpy.init(args=args)

    node = None

    try:

        node = LotInputBot3()

        spin_thread = threading.Thread(
            target=spin_in_background,
            args=(node,),
            daemon=True,
        )

        spin_thread.start()

        node.run()

    except RuntimeError as error:

        print(f"Startup error: {error}")

    except KeyboardInterrupt:

        pass

    finally:

        if rclpy.ok():
            rclpy.shutdown()

        if node is not None:
            node.destroy_node()


if __name__ == "__main__":
    main()
