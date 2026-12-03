string text
uint8 volume 100
# Agent turn this clause belongs to (0 = untagged). A barge-in drops queued and
# late-arriving requests from turns at or below the last one it interrupted.
uint32 turn_id 0
# True while more clauses of the same reply are coming: TTS keeps `speaking`
# high between them. An empty `text` with more_follows=false ends the reply.
bool more_follows false
# Delivery for this clause (Libra TTS): '' = the voice's normal read, or one of
# warm cheerful excited sad frightened calm serious wry tender whispering
# dramatic documentary, optionally followed by a pace: "calm slow", "excited fast".
# The agent sets one style for a whole reply. Sound tags (<laugh>, <sigh>, ...)
# go inline in `text`.
string style ""
