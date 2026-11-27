import json
import unittest
from unittest.mock import patch
from voice_command_ros.core import IntentRecognizer, SpeechRecognizer, validate_result


class CoreTests(unittest.TestCase):
    def test_valid_and_invalid_commands(self):
        for command in ('left', 'right', 'forward', 'backward', 'go', 'stop', 'unknown'):
            self.assertEqual(validate_result(' ' + command + '\n'), command)
        for value in ('run', 'left right', 'left.', 'go now', 'go.', 'GO', '向左',
                      '{"command":"left"}', '{"command":"go"}', [], {}, None):
            with self.assertRaises(ValueError):
                validate_result(value)

    def test_empty_text_never_calls_model(self):
        with patch('urllib.request.build_opener') as opener:
            self.assertEqual(IntentRecognizer().recognize('  '), 'unknown')
            self.assertEqual(IntentRecognizer().recognize('前' * 301), 'unknown')
            opener.assert_not_called()

    def test_silence_never_decodes(self):
        import numpy as np
        recognizer = SpeechRecognizer.__new__(SpeechRecognizer)
        self.assertEqual(recognizer.recognize(np.zeros(16000)), '')
        self.assertEqual(recognizer.recognize(np.array([float('nan')])), '')

    def test_unrepresentable_motion_parameters_are_rejected(self):
        with patch('urllib.request.build_opener') as opener:
            for text in ('向前走半米', '向右转90度', '走三秒', '后退两步', '出发三秒'):
                self.assertEqual(IntentRecognizer().recognize(text), 'unknown')
            opener.assert_not_called()

    def test_go_model_response_is_accepted_through_semantic_pipeline(self):
        from io import BytesIO
        for text in ('走', '出发'):
            with self.subTest(text=text), patch('urllib.request.build_opener') as factory:
                factory.return_value.open.return_value = BytesIO(json.dumps({'choices': [
                    {'finish_reason': 'stop', 'message': {'content': ' go\n'}}]}).encode())
                intent = IntentRecognizer()
                self.assertEqual(intent.recognize(text), 'go')
                self.assertEqual(intent.last_diagnostic['status'], 'ok')
                request = factory.return_value.open.call_args[0][0]
                self.assertEqual(json.loads(request.data)['messages'][-1]['content'], text)

    def test_go_in_question_or_negation_does_not_bypass_model(self):
        from io import BytesIO
        for text in ('不要出发', '现在出发吗？', '他说出发'):
            with self.subTest(text=text), patch('urllib.request.build_opener') as factory:
                factory.return_value.open.return_value = BytesIO(json.dumps({'choices': [
                    {'finish_reason': 'stop', 'message': {'content': 'unknown'}}]}).encode())
                self.assertEqual(IntentRecognizer().recognize(text), 'unknown')
                factory.return_value.open.assert_called_once()

    def test_question_sent_to_model_without_keyword_shortcut(self):
        class Response:
            def __enter__(self): return self
            def __exit__(self, *args): pass
            def read(self):
                return json.dumps({'choices': [{'finish_reason': 'stop', 'message': {
                    'content': 'unknown'}}]}).encode()
        with patch('urllib.request.build_opener') as factory:
            factory.return_value.open.return_value = Response()
            self.assertEqual(IntentRecognizer().recognize('为什么前进？'), 'unknown')
            request = factory.return_value.open.call_args[0][0]
            payload = json.loads(request.data)
            self.assertEqual(payload['messages'][-1]['content'], '为什么前进？')
            self.assertNotIn('response_format', payload)
            self.assertNotIn('grammar', payload)

    def test_bad_or_truncated_model_output_never_becomes_command(self):
        from io import BytesIO
        cases = [('stop', '向左走'), ('stop', '{"command":"left"} extra'),
                 ('stop', '{"command":"run"}'),
                 ('stop', '{"command":"left","distance":2}'),
                 ('length', 'left'), ('length', 'go'), ('stop', 'go now'),
                 ('stop', 'forward because you asked'),
                 ('stop', None)]
        for reason, content in cases:
            with self.subTest(content=content, reason=reason):
                body = {'choices': [{'finish_reason': reason, 'message': {'content': content}}]}
                with patch('urllib.request.build_opener') as factory:
                    factory.return_value.open.return_value = BytesIO(json.dumps(body).encode())
                    self.assertEqual(IntentRecognizer().recognize('向左走'), 'unknown')

    def test_diagnostics_distinguish_unknown_and_truncation(self):
        from io import BytesIO
        for reason, raw, status in [('stop', 'unknown', 'model_unknown'),
                                    ('length', 'forward', 'output_truncated'),
                                    ('stop', 'forward extra', 'invalid_label'),
                                    ('stop', 'forward', 'ok')]:
            with patch('urllib.request.build_opener') as factory:
                factory.return_value.open.return_value = BytesIO(json.dumps({'choices': [
                    {'finish_reason': reason, 'message': {'content': raw}}]}).encode())
                intent = IntentRecognizer()
                intent.recognize('前进。')
                self.assertEqual(intent.last_diagnostic['status'], status)
                self.assertEqual(intent.last_diagnostic['raw_response'], raw)


if __name__ == '__main__':
    unittest.main()
