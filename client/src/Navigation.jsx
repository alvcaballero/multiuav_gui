import { Suspense, lazy } from 'react';
import { Navigate, Route, Routes, useNavigate } from 'react-router-dom';
import { useAsyncTask } from './reactHelper';
import App from './App';
import useQuery from './common/util/useQuery';
import MainPage from './pages/MainPage';
import { LOADER } from './common/theme/palette';

const MissionPage = lazy(() => import('./pages/MissionPage'));
const MissionPageTest = lazy(() => import('./pages/other/MissionPageTest'));
const ReplayPage = lazy(() => import('./pages/other/ReplayPage'));
const DevicePage = lazy(() => import('./pages/DevicePage'));
const DeviceMessagesPage = lazy(() => import('./pages/DeviceMessagesPage'));
const CameraPage = lazy(() => import('./pages/CameraPage'));
const EventsPage = lazy(() => import('./pages/reports/EventsPage'));
const TopicsPage = lazy(() => import('./pages/other/TopicsPage'));
const PlanningPage = lazy(() => import('./pages/PlanningPage'));
const SchedulesPage = lazy(() => import('./pages/SchedulesPage'));
const MissionReportPage = lazy(() => import('./pages/reports/MissionReportPage'));
const MissionReportTaskPage = lazy(() => import('./pages/reports/MissionReportTaskPage'));
const MissionPlanReportPage = lazy(() => import('./pages/reports/MissionPlanReportPage'));
const MissionDetailReportPage = lazy(() => import('./pages/reports/MissionDetailReportPage'));
const SettingsCategoryPage = lazy(() => import('./settings/SettingsCategoryPage'));
const SettingsCategoryPageEdit = lazy(() => import('./settings/SettingsCategoryPageEdit'));
const SettingsDevicesPage = lazy(() => import('./settings/SettingsDevicesPage'));
const SettingsDevicesPageEdit = lazy(() => import('./settings/SettingsDevicesPageEdit'));
const SettingsElementTypesPage = lazy(() => import('./settings/SettingsElementTypesPage'));
const SettingsElementTypesPageEdit = lazy(() => import('./settings/SettingsElementTypesPageEdit'));
const SettingsDeviceModelsPage = lazy(() => import('./settings/SettingsDeviceModelsPage'));
const GeofencesPage = lazy(() => import('./pages/other/GeofencesPage'));
const GeofencePage = lazy(() => import('./settings/GeofencePage'));
const ChatPage = lazy(() => import('./pages/ChatPage'));
const MainPage3D = lazy(() => import('./pages/MainPage3D'));
const DevicePage3D = lazy(() => import('./pages/DevicePage3D'));

const PageLoader = () => (
  <div
    style={{
      position: 'fixed',
      inset: 0,
      display: 'flex',
      alignItems: 'center',
      justifyContent: 'center',
      zIndex: 9999,
    }}
  >
    <div
      style={{
        width: 48,
        height: 48,
        border: `4px solid ${LOADER.track}`,
        borderTopColor: LOADER.arc,
        borderRadius: '50%',
        animation: 'page-spin 0.8s linear infinite',
      }}
    />
    <style>{`@keyframes page-spin { to { transform: rotate(360deg); } }`}</style>
  </div>
);

const Navigation = () => {
  const navigate = useNavigate();

  const query = useQuery();

  useAsyncTask(async () => {
    if (!query.get('redirect')) return;
    navigate('/');
  }, [query, navigate]);

  return (
    <Suspense fallback={<PageLoader />}>
      <Routes>
        <Route path="/" element={<App />}>
          <Route index element={<MainPage />} />

          <Route path="chat" element={<ChatPage />} />
          <Route path="3Dview" element={<MainPage3D />} />
          <Route path="3Deditor" element={<Navigate to="/mission?view=3d&tab=scene" replace />} />
          <Route path="3Dmission" element={<Navigate to="/mission?view=3d" replace />} />

          <Route path="mission" element={<MissionPage />} />
          <Route path="missiontest" element={<MissionPageTest />} />
          <Route path="planning" element={<PlanningPage />} />
          <Route path="schedules" element={<SchedulesPage />} />
          <Route path="camera" element={<CameraPage />} />
          <Route path="device/:id" element={<DevicePage />} />
          <Route path="device/:id/messages" element={<DeviceMessagesPage />} />
          <Route path="device3d/:id" element={<DevicePage3D />} />

          <Route path="replay" element={<ReplayPage />} />
          <Route path="topics" element={<TopicsPage />} />
          <Route path="geofences" element={<GeofencesPage />} />

          <Route path="event/:id" element={<EventsPage />} />

          <Route path="settings">
            <Route path="devices" element={<SettingsDevicesPage />} />
            <Route path="devices/:id" element={<SettingsDevicesPageEdit />} />
            <Route path="category" element={<SettingsCategoryPage />} />
            <Route path="category/new" element={<SettingsCategoryPageEdit />} />
            <Route path="category/:id" element={<SettingsCategoryPageEdit />} />
            <Route path="elementTypes" element={<SettingsElementTypesPage />} />
            <Route path="elementTypes/new" element={<SettingsElementTypesPageEdit />} />
            <Route path="elementTypes/:id" element={<SettingsElementTypesPageEdit />} />
            <Route path="deviceModels" element={<SettingsDeviceModelsPage />} />
            <Route path="geofence/:id" element={<GeofencePage />} />
          </Route>

          <Route path="reports">
            <Route index element={<Navigate to="mission" replace />} />
            <Route path="events" element={<EventsPage />} />
            <Route path="mission" element={<MissionReportPage />} />
            <Route path="mission/:id" element={<MissionDetailReportPage />} />
            <Route path="task" element={<MissionReportTaskPage />} />
            <Route path="plans" element={<MissionPlanReportPage />} />
          </Route>
        </Route>
      </Routes>
    </Suspense>
  );
};

export default Navigation;
