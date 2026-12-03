import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import Mock, patch

from restart_gazebo_mirror import restart_stack, run_request, write_result


class PlayRestartTests(unittest.TestCase):
    def test_only_restarts_existing_sim_with_paths_passed_as_arguments(self):
        with tempfile.TemporaryDirectory(prefix='play restart ') as folder:
            repo=Path(folder).resolve(); (repo/'compose.yaml').write_text('services: {}')
            runner=Mock(return_value=subprocess.CompletedProcess([],0,'',''))
            with patch('restart_gazebo_mirror.find_docker',return_value='/docker'):
                restart_stack(repo,runner)
            args,kwargs=runner.call_args
            self.assertEqual(args[0],['/docker','compose','-f',str(repo/'compose.yaml'),'restart','--timeout','5','sim'])
            self.assertEqual(kwargs['cwd'],str(repo))
            self.assertEqual(kwargs['timeout'],60)
            self.assertNotIn('shell',kwargs)

    def test_missing_compose_does_not_run_docker(self):
        with tempfile.TemporaryDirectory() as folder:
            runner=Mock()
            with self.assertRaises(FileNotFoundError):restart_stack(folder,runner)
            runner.assert_not_called()

    def test_failed_restart_cannot_report_success(self):
        with tempfile.TemporaryDirectory() as folder:
            repo=Path(folder).resolve();(repo/'compose.yaml').touch()
            runner=Mock(return_value=subprocess.CompletedProcess([],1,'','Docker daemon unavailable'))
            with patch('restart_gazebo_mirror.find_docker',return_value='/docker'):
                with self.assertRaisesRegex(RuntimeError,'daemon unavailable'):restart_stack(repo,runner)

    def test_each_play_has_a_correlated_result_and_replaces_the_previous_result(self):
        with tempfile.TemporaryDirectory() as folder:
            output=Path(folder)/'Logs/result.json';restart=Mock()
            for request in ('first-play','second-play'):
                self.assertEqual(run_request(folder,output,request,restart),0)
                result=json.loads(output.read_text())
                self.assertEqual(result['requestId'],request)
                self.assertTrue(result['success'])
            self.assertEqual(restart.call_count,2)
            self.assertEqual(list(output.parent.glob('*.tmp')),[])

    def test_timeout_and_missing_docker_report_failure_to_editor(self):
        for error in (subprocess.TimeoutExpired('docker',60),FileNotFoundError('Docker CLI missing')):
            with self.subTest(error=error),tempfile.TemporaryDirectory() as folder:
                output=Path(folder)/'result.json'
                self.assertEqual(run_request(folder,output,'play',Mock(side_effect=error)),1)
                result=json.loads(output.read_text())
                self.assertFalse(result['success'])
                self.assertTrue(result['error'])
                self.assertEqual(result['requestId'],'play')


if __name__=='__main__':unittest.main()
