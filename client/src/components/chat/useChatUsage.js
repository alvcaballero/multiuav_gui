import { useEffect, useState } from 'react';
import { fetchChatUsage, summarizeUsage } from '../../common/util/chatUsage';

/**
 * The tokens the open chat has spent, read again every time `revision` changes.
 *
 * No polling: the server stores the usage of a request before it sends the messages that came out of
 * it, so a new message is the signal that there is something new to read.
 *
 * @param {?string} chatId
 * @param {string} revision - changes when the usage may have changed
 * @param {boolean} enabled - false while the panel is closed
 * @returns {?object} see `summarizeUsage`
 */
const useChatUsage = (chatId, revision, enabled) => {
  const [loaded, setLoaded] = useState(null);

  useEffect(() => {
    if (!enabled || !chatId) return undefined;
    let cancelled = false;
    fetchChatUsage(chatId)
      .then((usage) => {
        if (!cancelled) setLoaded({ chatId, usage });
      })
      .catch((error) => console.error('Error fetching chat usage:', error));
    return () => {
      cancelled = true;
    };
  }, [chatId, revision, enabled]);

  // While another chat loads, what is in memory belongs to the previous one: show nothing.
  return loaded?.chatId === chatId ? summarizeUsage(loaded.usage) : null;
};

export default useChatUsage;
